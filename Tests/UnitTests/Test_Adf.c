/**
 * \author Mr.Nobody
 * \file Test_Adf.c
 * \ingroup Adf
 * \brief Unit tests of the Adf module (STM32H5, ADF1 of the H5E4 / H5E5 / H5F4 / H5F5 lines).
 *
 * Adf.c, Adf_Acq.c, Adf_Sad.c and Adf_Reg.c are compiled unchanged, the ADF registers are emulated by RegMem, the
 * Rcc, Nvic, Gpio and Gpdma modules are mocks. The hardware model of RegMem (UtAdf_HwModel) follows the enable bits of
 * the clock generator, the serial interface, the filter and the sound activity detector with their active flags
 * (RM0517 37.4.12), it does not emulate the FIFO or the detector: the tests set the flags, the data register and the
 * state of the detector directly. The flags that are cleared by writing one are plain memory bits, so the tests check
 * which flags the module writes. The Gpdma channel is a mock, the tests call the callbacks that the module
 * registered. On the lines without ADF1 the peripheral tests are ignored, the last test checks that every function
 * returns an error there.
 *
 * Limits: the real timing of the filter, the decimation of the filter, the data stream and the algorithm of the sound
 * activity detector are not emulated (the integration tests on the target check them).
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "RegMem.h"                         /* Register memory emulation      */
#include "Adf_Port.h"                       /* Module under test (public)     */
#include "Adf.h"                            /* Module under test (private)    */
#include "MockRcc_Port.h"                   /* RCC module mock                */
#include "MockNvic_Port.h"                  /* NVIC module mock               */
#include "MockGpio_Port.h"                  /* GPIO module mock               */
#include "MockGpdma_Port.h"                 /* GPDMA module mock              */
#include "Stm32.h"                          /* ADF registers definition       */
/* ============================= TYPEDEFS =================================== */
/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Kernel clock of the tests (an audio clock) */
#define UT_ADF_KERNEL_CLK_HZ                ( 12288000u )

/** Bus clock of the tests */
#define UT_ADF_BUS_CLK_HZ                   ( 100000000u )

/** Bus clock that is slower than the processing clock */
#define UT_ADF_BUS_CLK_SLOW_HZ              ( 1000000u )

/** Bit clock of a PDM microphone */
#define UT_ADF_PDM_CLK_HZ                   ( 2048000u )

/** Bit clock above the limit of the PDM interface */
#define UT_ADF_PDM_CLK_TOO_FAST_HZ          ( 6000000u )

/** Bit clock of an SPI sensor */
#define UT_ADF_SPI_CLK_HZ                   ( 2048000u )

/** Symbol rate of a Manchester sensor */
#define UT_ADF_MANCHESTER_CLK_HZ            ( 6000000u )

/** Kernel clock of the Manchester test */
#define UT_ADF_MANCHESTER_KERNEL_HZ         ( 100000000u )

/** Processing clock that follows from the kernel clock and the PDM bit clock */
#define UT_ADF_PROC_CLK_HZ                  ( 4096000u )

/** PROCDIV field value of the PDM configuration (divider 3) */
#define UT_ADF_PROCDIV_FIELD                ( 2u )

/** CCKDIV field value of the PDM configuration (divider 2) */
#define UT_ADF_CCKDIV_FIELD                 ( 1u )

/** CCKDIV field value of the divider 6 */
#define UT_ADF_CCKDIV_FIELD_FAST            ( 5u )

/** STH field value without a symbol threshold */
#define UT_ADF_STH_DEFAULT                  ( 31u )

/** STH field value of the Manchester test (50 MHz processing clock, 6 MHz symbol rate) */
#define UT_ADF_STH_MANCHESTER               ( 5u )

/** SITFMOD field value of the Manchester interface */
#define UT_ADF_SITFMOD_MANCHESTER           ( 2u )

/** SITFMOD field value of the SPI interface */
#define UT_ADF_SITFMOD_SPI                  ( 1u )

/** SCKSRC field value of the common clock 1 */
#define UT_ADF_SCKSRC_CCK1                  ( 1u )

/** Interrupt priority of the tests */
#define UT_ADF_IRQ_PRIO                     ( 6u )

/** Output rate of the tests */
#define UT_ADF_OUTPUT_RATE_HZ               ( 16000u )

/** Output rate of the plain Sinc4 test */
#define UT_ADF_OUTPUT_RATE_PLAIN_HZ         ( 32000u )

/** Tolerance of the output rate of the tests (thousandths) */
#define UT_ADF_TOLERANCE                    ( 10u )

/** Decimation of the plain Sinc4 test (no reshape filter, 32 kHz) */
#define UT_ADF_DECIMATION_PLAIN             ( 64u )

/** Decimation of the test of an unknown CIC order */
#define UT_ADF_SMALL_DECIMATION             ( 2u )

/** Decimation of the CIC filter for the output rate of the tests (Sinc5, reshape filter) */
#define UT_ADF_DECIMATION                   ( 32u )

/** MCICD field value of the decimation of the tests */
#define UT_ADF_MCICD_FIELD                  ( 31u )

/** MCICD field value of the plain Sinc4 test (decimation 64) */
#define UT_ADF_MCICD_PLAIN_FIELD            ( 63u )

/** CICMOD field value of the Sinc4 filter */
#define UT_ADF_CICMOD_SINC4                 ( 4u )

/** CICMOD field value of the Sinc5 filter */
#define UT_ADF_CICMOD_SINC5                 ( 5u )

/** SCALE field value of the automatic gain of Sinc5 with the decimation 32 and the reshape filter */
#define UT_ADF_SCALE_RESHAPE                ( 39u )

/** SCALE field value of the automatic gain of Sinc5 with the decimation 32 without the reshape filter */
#define UT_ADF_SCALE_PLAIN                  ( 43u )

/** SCALE field value of the gain -6.0 dB */
#define UT_ADF_SCALE_MINUS_6_DB             ( 46u )

/** SCALE field value of the gain -8.5 dB */
#define UT_ADF_SCALE_MINUS_8_5_DB           ( 45u )

/** SCALE field value of the lowest gain step */
#define UT_ADF_SCALE_LOWEST                 ( 32u )

/** SCALE field value of the last negative gain step */
#define UT_ADF_SCALE_LAST_NEGATIVE          ( 47u )

/** SCALE field value of the highest gain step */
#define UT_ADF_SCALE_HIGHEST                ( 24u )

/** Gain step of 0 dB */
#define UT_ADF_STEP_ZERO_DB                 ( 16u )

/** Last gain step with a negative gain */
#define UT_ADF_STEP_LAST_NEGATIVE           ( 15u )

/** Highest gain step */
#define UT_ADF_STEP_HIGHEST                 ( 40u )

/** Gain -6.0 dB in the tenths of a decibel */
#define UT_ADF_GAIN_MINUS_6_DB              ( -60 )

/** Gain between two steps (-6.5 dB), the lower step -8.5 dB is used */
#define UT_ADF_GAIN_BETWEEN_STEPS           ( -65 )

/** Gain below the lowest step */
#define UT_ADF_GAIN_TOO_LOW                 ( -500 )

/** Sample word of the tests (24 significant bits) */
#define UT_ADF_SAMPLE_WORD                  ( 0x12345600 )

/** The sample word with 16 significant bits */
#define UT_ADF_SAMPLE_WORD_16               ( 0x12340000 )

/** Sample word of the streams */
#define UT_ADF_STREAM_WORD                  ( 0x00010000 )

/** Count of the samples of the test streams */
#define UT_ADF_STREAM_CNT                   ( 4u )

/** Count of the samples stored in the buffer of the test streams at the half of the buffer */
#define UT_ADF_STREAM_HALF_CNT              ( 2u )

/** Count of the samples that one pass of the FIFO service reads at most */
#define UT_ADF_DRAIN_MAX                    ( 16u )

/** Block size of the DMA transfer of the test stream (bytes) */
#define UT_ADF_STREAM_BLOCK_BYTES           ( 16u )

/** Request line of the DMA of the filter (RM0517, the GPDMA1 request table) */
#define UT_ADF_DMA_REQUEST_FLT0             ( 150u )

/** Discarded samples of the tests */
#define UT_ADF_DISCARD_CNT                  ( 3u )

/** TRGSRC field value of adf_trgi (EXTI line 15) */
#define UT_ADF_TRGSRC_EXTI15                ( 2u )

/** ACQMOD field value: asynchronous single */
#define UT_ADF_ACQMOD_ASYNC_SINGLE          ( 1u )

/** ACQMOD field value: synchronous continuous */
#define UT_ADF_ACQMOD_SYNC_CONTINUOUS       ( 2u )

/** ACQMOD field value: synchronous single */
#define UT_ADF_ACQMOD_SYNC_SINGLE           ( 3u )

/** Kernel clock that is slower than the processing clock */
#define UT_ADF_SLOW_KERNEL_HZ               ( 1000000u )

/** Lowest processing clock above the slow kernel clock */
#define UT_ADF_SLOW_PROC_MIN_HZ             ( 2000000u )

/** Kernel clock of the test without a divider near the common clock */
#define UT_ADF_ODD_KERNEL_HZ                ( 10000000u )

/** Lowest processing clock of that test */
#define UT_ADF_ODD_PROC_MIN_HZ              ( 6000000u )

/** Common clock that the kernel clock cannot make within the tolerance */
#define UT_ADF_ODD_CCK_HZ                   ( 3000000u )

/** Kernel clock of the test with a lowest ratio of zero */
#define UT_ADF_RATIO_KERNEL_HZ              ( 4000000u )

/** Processing and common clock of that test */
#define UT_ADF_RATIO_CLK_HZ                 ( 1000000u )

/** Processing clock divider of that test */
#define UT_ADF_RATIO_PROC_DIV               ( 4u )

/** Processing clock divider of the kernel clock and the lowest processing clock without a common clock */
#define UT_ADF_NOCCK_PROC_DIV               ( 16u )

/** Kernel clock above the range of the processing clock divider */
#define UT_ADF_HIGH_KERNEL_HZ               ( 400000000u )

/** Lowest processing clock of the clock reconfiguration */
#define UT_ADF_MIN_PROC_HZ                  ( 8192000u )

/** Bit clock that needs the decimation 48 */
#define UT_ADF_FAST_INPUT_HZ                ( 3072000u )

/** Decimation of the Sinc4 filter for the fast bit clock */
#define UT_ADF_DECIMATION_FAST              ( 48u )

/** Requested output rate that is 6.2 thousandths off the achieved one */
#define UT_ADF_OUTPUT_RATE_OFF_HZ           ( 16100u )

/** Tolerance that accepts the achieved rate */
#define UT_ADF_TOLERANCE_HIGH               ( 7u )

/** Tolerance that rejects the achieved rate */
#define UT_ADF_TOLERANCE_LOW                ( 6u )

/** Tolerance above the limit */
#define UT_ADF_TOLERANCE_ABOVE_MAX          ( 1001u )

/** Widest tolerance */
#define UT_ADF_TOLERANCE_WIDE               ( 1000u )

/** Output rate that the processing clock is too slow for */
#define UT_ADF_FAST_OUTPUT_RATE_HZ          ( 100000u )

/** Decimation whose CIC output is above the range of the gain search */
#define UT_ADF_HUGE_DECIMATION              ( 1000u )

/** Register pattern that a rejected request must not change */
#define UT_ADF_REG_PATTERN                  ( 0x1A2B3C4Du )

/** Register pattern of the detector control register that a rejected request must not change (detector disabled) */
#define UT_ADF_SADCR_PATTERN                ( 0x1A2B3C4Cu )

/** Bits above the 15 bit level in the register of the noise level (they are not a part of the level) */
#define UT_ADF_SAD_LEVEL_UPPER_BITS         ( 0x80000000u )

/** Value that a function writes to an output that it must not touch */
#define UT_ADF_SENTINEL                     ( 0x5A5A5A5A )

/** Value that a function writes to a 16 bit output that it must not touch */
#define UT_ADF_SENTINEL_16                  ( 0x5A5Au )

/** Count of two events (calls of a callback) */
#define UT_ADF_TWO_EVENTS                   ( 2u )

/** Count of the pins of the Init pin test and of the pin test */
#define UT_ADF_PIN_CNT                      ( 2u )

/** Minimum noise level of the detector configuration of the tests */
#define UT_ADF_SAD_NOISE_MIN                ( 8191u )

/** Noise level of the detector test */
#define UT_ADF_SAD_NOISE_LEVEL              ( 1234u )

/** SADST field value: learning */
#define UT_ADF_SADST_LEARN                  ( 0u )

/** SADST field value: monitoring */
#define UT_ADF_SADST_MONITOR                ( 1u )

/** SADST field value: reserved */
#define UT_ADF_SADST_RESERVED               ( 2u )

/** SADST field value: sound detected */
#define UT_ADF_SADST_DETECT                 ( 3u )

/** SADMOD field value of the sound mode */
#define UT_ADF_SADMOD_SOUND                 ( 1u )

/** SADMOD field value of the noise mode */
#define UT_ADF_SADMOD_NOISE                 ( 2u )

/** DATCAP field value of the capture on a sound */
#define UT_ADF_DATCAP_ON_SOUND              ( 1u )

/** DATCAP field value of the capture all the time */
#define UT_ADF_DATCAP_ALWAYS                ( 3u )

/** FRSIZE field value of the frame of 512 samples */
#define UT_ADF_FRSIZE_512                   ( 6u )

/** FRSIZE field value of the frame of 64 samples */
#define UT_ADF_FRSIZE_64                    ( 3u )

/** SNTHR field value of the default threshold (12 dB) */
#define UT_ADF_SNTHR_12_DB                  ( 3u )

/** SNTHR field value of the threshold 24.1 dB */
#define UT_ADF_SNTHR_24_1_DB                ( 7u )

/** LFRNB field value of 32 learning frames */
#define UT_ADF_LFRNB_32                     ( 4u )

/** LFRNB field value of 4 learning frames */
#define UT_ADF_LFRNB_4                      ( 1u )

/** HGOVR field value of the hangover of 8 frames */
#define UT_ADF_HGOVR_8                      ( 1u )

/** HGOVR field value of the hangover of 512 frames */
#define UT_ADF_HGOVR_512                    ( 7u )

/** Mask of the detector fields that the configuration writes in the control register */
#define UT_ADF_SADCR_CONFIG_MASK            ( MDF_SADCR_SADMOD_Msk | MDF_SADCR_FRSIZE_Msk | MDF_SADCR_HYSTEN_Msk | \
                                              MDF_SADCR_DETCFG_Msk | MDF_SADCR_DATCAP_Msk                          )

/** Mask of the status flags that the module clears by writing one (every flag it owns) */
#define UT_ADF_ISR_CLEAR_ALL                ( MDF_DFLTISR_DOVRF | MDF_DFLTISR_SDDETF | MDF_DFLTISR_RFOVRF | \
                                              MDF_DFLTISR_CKABF | MDF_DFLTISR_SATF   | MDF_DFLTISR_SDLVLF   )

/* ============================ LOCAL VARIABLES ============================= */

#if defined(ADF1)

/** Bus clock that the Rcc stub returns */
static rcc_FreqHz_t utAdf_BusClk = UT_ADF_BUS_CLK_HZ;

/** Kernel clock that the Rcc stub returns */
static rcc_FreqHz_t utAdf_KernelClk = UT_ADF_KERNEL_CLK_HZ;

/** Last configuration passed to Gpio_Init and the count of the calls */
static gpio_Config_t utAdf_GpioConfig;
static uint32_t      utAdf_GpioInitCnt = 0u;

/** Results of the Gpio_Init() and Nvic_Set_PeriphIrq_Prio() stubs */
static gpio_RequestState_t utAdf_GpioResult     = GPIO_REQUEST_OK;
static nvic_RequestState_t utAdf_NvicPrioResult = NVIC_REQUEST_OK;

/** Interrupt handler registered in the Nvic mock and the priority that the module set */
static nvic_IsrCallback_t utAdf_IsrHandler = ADF_NULL_PTR;
static nvic_IrqPrio_t     utAdf_IrqPrio    = 0u;

/** Last Gpdma configuration (copy) passed to Gpdma_Init, its transfer configuration and the count of the calls */
static gpdma_ConfigStruct_t   utAdf_DmaConfig;
static gpdma_TransferConfig_t utAdf_DmaXfer;
static uint32_t               utAdf_DmaInitCnt = 0u;

/** Counters and last parameters of the callbacks of the application */
static uint32_t        utAdf_HalfCnt     = 0u;
static uint32_t        utAdf_CompleteCnt = 0u;
static uint32_t        utAdf_SadCnt      = 0u;
static adf_SadState_t  utAdf_SadState    = ADF_SAD_STATE_CNT;
static uint32_t        utAdf_ErrCnt      = 0u;
static adf_ErrorMask_t utAdf_ErrMask     = ADF_ERROR_NONE;

/** Buffer of the streams */
static adf_Sample_t utAdf_StreamBuffer[ UT_ADF_STREAM_CNT ];

/** Count of the samples stored in the buffer of the streams when the half callback was called */
static uint32_t utAdf_HalfStored = 0u;

/** Result of the Gpdma_Init() stub */
static gpdma_RequestState_t utAdf_GpdmaInitResult = GPDMA_REQUEST_OK;

#endif /* ADF1 */

/* ======================= FORWARD DECLARATIONS ============================= */

#if defined(ADF1)
static void                 UtAdf_HwModel               ( void );
static void                 UtAdf_HwModelSthNotKept     ( void );
static void                 UtAdf_HwModelBsmxStuck      ( void );
static void                 UtAdf_HwModelScaleNotKept   ( void );
static void                 UtAdf_HwModelSadCfgNotKept  ( void );
static rcc_RequestState_t   UtAdf_RccGetClkStub         ( rcc_PeriphId_t periphId,
                                                          rcc_FreqHz_t * const periphClk,
                                                          int callCnt );
static rcc_RequestState_t   UtAdf_RccGetBusClkStub      ( rcc_ClkBusId_t busId,
                                                          rcc_FreqHz_t * const busClk,
                                                          int callCnt );
static gpio_RequestState_t  UtAdf_GpioInitStub          ( gpio_Config_t *gpioConfig, int callCnt );
static nvic_RequestState_t  UtAdf_NvicHandlerStub       ( nvic_PeriphIrqList_t irqId,
                                                          const nvic_IsrCallback_t irqHandler,
                                                          int callCnt );
static nvic_RequestState_t  UtAdf_NvicPrioStub          ( nvic_PeriphIrqList_t irqId,
                                                          nvic_IrqPrio_t irqPrio,
                                                          int callCnt );
static gpdma_RequestState_t UtAdf_GpdmaDefaultStub      ( gpdma_ConfigStruct_t * const configStruct, int callCnt );
static gpdma_RequestState_t UtAdf_GpdmaInitStub         ( gpdma_ConfigStruct_t * const configStruct, int callCnt );
static void                 UtAdf_StreamHalfCallback    ( void );
static void                 UtAdf_StreamCompleteCallback( void );
static void                 UtAdf_SadCallback           ( adf_SadState_t sadState );
static void                 UtAdf_ErrorCallback         ( adf_ErrorMask_t errorMask );
static uint32_t             UtAdf_Field                 ( uint32_t regValue, uint32_t mask, uint32_t pos );
static void                 UtAdf_Mirror                ( volatile uint32_t * const reg,
                                                          uint32_t enableMask,
                                                          uint32_t activeMask );
static void                 UtAdf_Set_Mocks             ( void );
static adf_Config_t         UtAdf_Get_Config            ( void );
static void                 UtAdf_Init_Module           ( const adf_Config_t * const config );
static void                 UtAdf_Init_Pdm              ( void );
static adf_FilterConfig_t   UtAdf_Get_FilterConfig      ( void );
static void                 UtAdf_Configure_Filter      ( void );
static void                 UtAdf_Set_FilterRunning     ( void );
static void                 UtAdf_Set_SadState          ( uint32_t sadState );
static adf_StreamRequest_t  UtAdf_Get_StreamRequest     ( adf_BufferMode_t bufferMode );
static void                 UtAdf_Set_DmaMocks          ( void );
static void                 UtAdf_Start_DmaStream       ( adf_BufferMode_t bufferMode );
#endif /* ADF1 */

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );

#if defined(ADF1)
    utAdf_BusClk      = UT_ADF_BUS_CLK_HZ;
    utAdf_KernelClk   = UT_ADF_KERNEL_CLK_HZ;
    utAdf_GpioInitCnt = 0u;
    utAdf_GpioResult     = GPIO_REQUEST_OK;
    utAdf_NvicPrioResult = NVIC_REQUEST_OK;
    utAdf_DmaInitCnt  = 0u;
    utAdf_IsrHandler  = ADF_NULL_PTR;
    utAdf_IrqPrio     = 0u;
    utAdf_HalfCnt     = 0u;
    utAdf_CompleteCnt = 0u;
    utAdf_SadCnt      = 0u;
    utAdf_SadState    = ADF_SAD_STATE_CNT;
    utAdf_ErrCnt      = 0u;
    utAdf_ErrMask     = ADF_ERROR_NONE;
    utAdf_HalfStored  = 0u;

    for( uint32_t idx = 0u; UT_ADF_STREAM_CNT > idx; idx++ )
    {
        utAdf_StreamBuffer[ idx ] = 0;
    }
#endif /* ADF1 */
}


void tearDown( void )
{
    /* The mocks are verified by the framework, the HW model is stopped by the next RegMem_Reset */
    (void)RegMem_Set_ModelInactive();
}

/* ========================== MODULE VERSION ================================ */

/**
 * \brief   Adf_Get_ModuleVersion() returns the version of the module.
 *
 * \par Expected results
 * - Version is 1.0.0.
 */
void Ut_Adf_Get_ModuleVersion_Call_ReturnsVersion( void )
{
    const adf_ModuleVersion_t version = Adf_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( 1u, version.Major );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Patch );
}

/* ========================= DEFAULT CONFIGURATION =========================== */

/**
 * \brief   Adf_Get_DefaultConfig() rejects a null pointer.
 *
 * \par Expected results
 * - ADF_REQUEST_ERROR is returned.
 */
void Ut_Adf_Get_DefaultConfig_NullPtr_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_DefaultConfig( ADF_NULL_PTR ) );
}


/**
 * \brief   Adf_Get_DefaultConfig() fills a configuration with a PDM interface, the detector learning for one second
 *          and without a pin or a callback.
 *
 * \par Expected results
 * - ADF_REQUEST_OK is returned (ADF_REQUEST_ERROR on a line without ADF1, the configuration is not touched).
 * - The PLL1Q is the kernel clock, the transfer mode is POLL, the common clock pins are outputs.
 * - The interface is PDM of 2.048 MHz on the common clock 0, every pin is unused, every callback is null.
 * - The detector learns 32 frames of 512 samples and the configuration passes the check of Adf_Init().
 */
void Ut_Adf_Get_DefaultConfig_Call_FillsSafeDefaults( void )
{
#if defined(ADF1)
    adf_Config_t config;

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( ADF_KERNEL_CLK_PLL1Q, config.KernelClkSource );
    TEST_ASSERT_EQUAL( ADF_XFER_MODE_POLL, config.XferMode );
    TEST_ASSERT_EQUAL( ADF_CCK_OUTPUT, config.Clock.CckMode[ ADF_CCK_0 ] );
    TEST_ASSERT_EQUAL( ADF_CCK_OUTPUT, config.Clock.CckMode[ ADF_CCK_1 ] );
    TEST_ASSERT_EQUAL( ADF_CLOCK_PIN_UNUSED, config.CckPin[ ADF_CCK_0 ] );
    TEST_ASSERT_EQUAL( ADF_CLOCK_PIN_UNUSED, config.CckPin[ ADF_CCK_1 ] );
    TEST_ASSERT_EQUAL( ADF_SD_PIN_UNUSED, config.SdPin );
    TEST_ASSERT_EQUAL( ADF_SITF_PDM, config.Sitf.Mode );
    TEST_ASSERT_EQUAL( ADF_SITF_CLOCK_CCK0, config.Sitf.ClockSource );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_PDM_CLK_HZ, config.Sitf.ClockHz );
    TEST_ASSERT_EQUAL( GPDMA_PERIPH_1, config.Dma.PeriphId );
    TEST_ASSERT_EQUAL( GPDMA_CHANNEL_0, config.Dma.ChannelId );
    TEST_ASSERT_EQUAL( ADF_SAD_FRAME_512, config.Sad.FrameSize );
    TEST_ASSERT_EQUAL( ADF_SAD_LEARN_32, config.Sad.LearnFrames );
    TEST_ASSERT_EQUAL( ADF_SAD_CAPTURE_NONE, config.Sad.Capture );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, AdfSad_Check_Config( &config.Sad ) );
    TEST_ASSERT_NULL( (void *)config.StreamHalfCallback );
    TEST_ASSERT_NULL( (void *)config.StreamCompleteCallback );
    TEST_ASSERT_NULL( (void *)config.SadCallback );
    TEST_ASSERT_NULL( (void *)config.ErrorCallback );
#else
    adf_Config_t config;

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_DefaultConfig( &config ) );
#endif /* ADF1 */
}

/* ======================= CLOCK DIVIDERS (CALCULATION) ====================== */

/**
 * \brief   AdfPriv_Calc_ClockDividers() finds the exact dividers of an audio kernel clock.
 *
 * \par Expected results
 * - 12.288 MHz kernel clock, 2.048 MHz common clock, ratio of at least 2: the processing clock divider is 3 and the
 *   common clock divider is 2 (4.096 MHz processing clock).
 */
void Ut_Adf_CalcClockDividers_ExactAudioClock_ReturnsDividers( void )
{
#if defined(ADF1)
    adf_ClockDiv_t procDiv = 0u;
    adf_ClockDiv_t cckDiv  = 0u;

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK,
                       AdfPriv_Calc_ClockDividers( UT_ADF_KERNEL_CLK_HZ,
                                                   UT_ADF_PROC_CLK_HZ,
                                                   UT_ADF_PDM_CLK_HZ,
                                                   ADF_PROC_RATIO_PDM,
                                                   &procDiv,
                                                   &cckDiv ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_PROCDIV_FIELD + 1u, procDiv );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_CCKDIV_FIELD + 1u, cckDiv );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   AdfPriv_Calc_ClockDividers() without a common clock output uses the highest processing clock divider.
 *
 * \par Expected results
 * - 100 MHz kernel clock and at least 6 MHz: the divider is 16 and the common clock divider is 1.
 * - 400 MHz kernel clock and at least 1 MHz: the divider is limited to 128.
 */
void Ut_Adf_CalcClockDividers_NoCommonClock_ReturnsHighestDivider( void )
{
#if defined(ADF1)
    adf_ClockDiv_t procDiv = 0u;
    adf_ClockDiv_t cckDiv  = 0u;

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK,
                       AdfPriv_Calc_ClockDividers( UT_ADF_MANCHESTER_KERNEL_HZ,
                                                   UT_ADF_MANCHESTER_CLK_HZ,
                                                   0u,
                                                   1u,
                                                   &procDiv,
                                                   &cckDiv ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_NOCCK_PROC_DIV, procDiv );
    TEST_ASSERT_EQUAL_UINT32( 1u, cckDiv );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK,
                       AdfPriv_Calc_ClockDividers( UT_ADF_HIGH_KERNEL_HZ,
                                                   UT_ADF_SPI_CLK_HZ,
                                                   0u,
                                                   1u,
                                                   &procDiv,
                                                   &cckDiv ) );
    TEST_ASSERT_EQUAL_UINT32( ADF_PROC_DIV_MAX, procDiv );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   AdfPriv_Calc_ClockDividers() rejects a kernel clock that is slower than the processing clock and a common
 *          clock that no divider combination makes within the tolerance.
 *
 * \par Expected results
 * - 1 MHz kernel clock and at least 2 MHz: ADF_REQUEST_ERROR.
 * - 10 MHz kernel clock, 3 MHz common clock: the best combination is 11 % off, ADF_REQUEST_ERROR.
 * - The outputs are not changed.
 */
void Ut_Adf_CalcClockDividers_Unreachable_ReturnsError( void )
{
#if defined(ADF1)
    adf_ClockDiv_t procDiv = UT_ADF_SENTINEL;
    adf_ClockDiv_t cckDiv  = UT_ADF_SENTINEL;

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR,
                       AdfPriv_Calc_ClockDividers( UT_ADF_SLOW_KERNEL_HZ,
                                                   UT_ADF_SLOW_PROC_MIN_HZ,
                                                   0u,
                                                   1u,
                                                   &procDiv,
                                                   &cckDiv ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR,
                       AdfPriv_Calc_ClockDividers( UT_ADF_ODD_KERNEL_HZ,
                                                   UT_ADF_ODD_PROC_MIN_HZ,
                                                   UT_ADF_ODD_CCK_HZ,
                                                   ADF_PROC_RATIO_PDM,
                                                   &procDiv,
                                                   &cckDiv ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SENTINEL, procDiv );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SENTINEL, cckDiv );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   AdfPriv_Calc_ClockDividers() treats a lowest ratio of zero as one and rejects invalid parameters.
 *
 * \par Expected results
 * - 4 MHz kernel clock, 1 MHz common clock, lowest ratio 0: the dividers are 4 and 1.
 * - A null output pointer, a zero kernel clock and a zero lowest processing clock: ADF_REQUEST_ERROR.
 */
void Ut_Adf_CalcClockDividers_ZeroRatioAndBadParameter_UsesOneOrReturnsError( void )
{
#if defined(ADF1)
    adf_ClockDiv_t procDiv = 0u;
    adf_ClockDiv_t cckDiv  = 0u;

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK,
                       AdfPriv_Calc_ClockDividers( UT_ADF_RATIO_KERNEL_HZ,
                                                   UT_ADF_RATIO_CLK_HZ,
                                                   UT_ADF_RATIO_CLK_HZ,
                                                   0u,
                                                   &procDiv,
                                                   &cckDiv ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_RATIO_PROC_DIV, procDiv );
    TEST_ASSERT_EQUAL_UINT32( 1u, cckDiv );

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR,
                       AdfPriv_Calc_ClockDividers( UT_ADF_RATIO_KERNEL_HZ,
                                                   UT_ADF_RATIO_CLK_HZ,
                                                   UT_ADF_RATIO_CLK_HZ,
                                                   1u,
                                                   ADF_NULL_PTR,
                                                   &cckDiv ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR,
                       AdfPriv_Calc_ClockDividers( 0u,
                                                   UT_ADF_RATIO_CLK_HZ,
                                                   UT_ADF_RATIO_CLK_HZ,
                                                   1u,
                                                   &procDiv,
                                                   &cckDiv ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR,
                       AdfPriv_Calc_ClockDividers( UT_ADF_RATIO_KERNEL_HZ,
                                                   0u,
                                                   UT_ADF_RATIO_CLK_HZ,
                                                   1u,
                                                   &procDiv,
                                                   &cckDiv ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}

/* ======================= DECIMATION (CALCULATION) ========================== */

/**
 * \brief   AdfPriv_Calc_Decimation() finds the decimation of the audio rate and checks the limit of the CIC order.
 *
 * \par Expected results
 * - 2.048 MHz bitstream, 16 kHz, Sinc5, reshape filter: the decimation is 32.
 * - 3.072 MHz needs 48: Sinc5 allows 32 (ADF_REQUEST_ERROR), Sinc4 allows 76 (decimation 48).
 * - A rejected request does not change the output.
 */
void Ut_Adf_CalcDecimation_AudioRate_ReturnsDecimationWithinOrderLimit( void )
{
#if defined(ADF1)
    adf_Decimation_t decimation = 0u;

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK,
                       AdfPriv_Calc_Decimation( UT_ADF_PDM_CLK_HZ,
                                                UT_ADF_OUTPUT_RATE_HZ,
                                                UT_ADF_TOLERANCE,
                                                ADF_CIC_SINC5,
                                                ADF_FUNCTION_ACTIVE,
                                                &decimation ) );
    TEST_ASSERT_EQUAL_UINT16( UT_ADF_DECIMATION, decimation );

    decimation = (adf_Decimation_t)UT_ADF_SENTINEL;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR,
                       AdfPriv_Calc_Decimation( UT_ADF_FAST_INPUT_HZ,
                                                UT_ADF_OUTPUT_RATE_HZ,
                                                UT_ADF_TOLERANCE,
                                                ADF_CIC_SINC5,
                                                ADF_FUNCTION_ACTIVE,
                                                &decimation ) );
    TEST_ASSERT_EQUAL_UINT16( (adf_Decimation_t)UT_ADF_SENTINEL, decimation );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK,
                       AdfPriv_Calc_Decimation( UT_ADF_FAST_INPUT_HZ,
                                                UT_ADF_OUTPUT_RATE_HZ,
                                                UT_ADF_TOLERANCE,
                                                ADF_CIC_SINC4,
                                                ADF_FUNCTION_ACTIVE,
                                                &decimation ) );
    TEST_ASSERT_EQUAL_UINT16( UT_ADF_DECIMATION_FAST, decimation );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   AdfPriv_Calc_Decimation() accepts the achieved rate within the tolerance and rejects it outside of it.
 *
 * \par Expected results
 * - 16.1 kHz requested, 16 kHz achieved (6.2 thousandths off): tolerance 7 is accepted, tolerance 6 is rejected.
 */
void Ut_Adf_CalcDecimation_ToleranceBoundary_AcceptsAndRejects( void )
{
#if defined(ADF1)
    adf_Decimation_t decimation = 0u;

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK,
                       AdfPriv_Calc_Decimation( UT_ADF_PDM_CLK_HZ,
                                                UT_ADF_OUTPUT_RATE_OFF_HZ,
                                                UT_ADF_TOLERANCE_HIGH,
                                                ADF_CIC_SINC5,
                                                ADF_FUNCTION_ACTIVE,
                                                &decimation ) );
    TEST_ASSERT_EQUAL_UINT16( UT_ADF_DECIMATION, decimation );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR,
                       AdfPriv_Calc_Decimation( UT_ADF_PDM_CLK_HZ,
                                                UT_ADF_OUTPUT_RATE_OFF_HZ,
                                                UT_ADF_TOLERANCE_LOW,
                                                ADF_CIC_SINC5,
                                                ADF_FUNCTION_ACTIVE,
                                                &decimation ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   AdfPriv_Calc_Decimation() rejects invalid parameters and a ratio below the lowest decimation.
 *
 * \par Expected results
 * - A null output pointer, a zero input rate, a zero output rate, an unknown CIC order and a tolerance above 1000:
 *   ADF_REQUEST_ERROR.
 * - A ratio of 1 (2.048 MHz bitstream, 512 kHz output, reshape filter, ratio 1): ADF_REQUEST_ERROR.
 */
void Ut_Adf_CalcDecimation_InvalidParameter_ReturnsError( void )
{
#if defined(ADF1)
    adf_Decimation_t decimation = 0u;

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR,
                       AdfPriv_Calc_Decimation( UT_ADF_PDM_CLK_HZ,
                                                UT_ADF_OUTPUT_RATE_HZ,
                                                UT_ADF_TOLERANCE,
                                                ADF_CIC_SINC5,
                                                ADF_FUNCTION_ACTIVE,
                                                ADF_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR,
                       AdfPriv_Calc_Decimation( 0u,
                                                UT_ADF_OUTPUT_RATE_HZ,
                                                UT_ADF_TOLERANCE,
                                                ADF_CIC_SINC5,
                                                ADF_FUNCTION_ACTIVE,
                                                &decimation ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR,
                       AdfPriv_Calc_Decimation( UT_ADF_PDM_CLK_HZ,
                                                0u,
                                                UT_ADF_TOLERANCE,
                                                ADF_CIC_SINC5,
                                                ADF_FUNCTION_ACTIVE,
                                                &decimation ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR,
                       AdfPriv_Calc_Decimation( UT_ADF_PDM_CLK_HZ,
                                                UT_ADF_OUTPUT_RATE_HZ,
                                                UT_ADF_TOLERANCE,
                                                ADF_CIC_CNT,
                                                ADF_FUNCTION_ACTIVE,
                                                &decimation ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR,
                       AdfPriv_Calc_Decimation( UT_ADF_PDM_CLK_HZ,
                                                UT_ADF_OUTPUT_RATE_HZ,
                                                UT_ADF_TOLERANCE_ABOVE_MAX,
                                                ADF_CIC_SINC5,
                                                ADF_FUNCTION_ACTIVE,
                                                &decimation ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR,
                       AdfPriv_Calc_Decimation( UT_ADF_PDM_CLK_HZ,
                                                ( UT_ADF_PDM_CLK_HZ / ADF_RESHAPE_DECIMATION ),
                                                UT_ADF_TOLERANCE_WIDE,
                                                ADF_CIC_SINC5,
                                                ADF_FUNCTION_ACTIVE,
                                                &decimation ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   AdfPriv_Calc_OutputRate() calculates the rate of a decimation ratio.
 *
 * \par Expected results
 * - 2.048 MHz, decimation 32, reshape filter: 16 kHz. Without the reshape filter and the decimation 64: 32 kHz.
 * - A zero decimation: 0 Hz.
 */
void Ut_Adf_CalcOutputRate_Decimation_ReturnsRate( void )
{
#if defined(ADF1)
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_OUTPUT_RATE_HZ,
                              AdfPriv_Calc_OutputRate( UT_ADF_PDM_CLK_HZ, UT_ADF_DECIMATION, ADF_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_OUTPUT_RATE_PLAIN_HZ,
                              AdfPriv_Calc_OutputRate( UT_ADF_PDM_CLK_HZ,
                                                       UT_ADF_DECIMATION_PLAIN,
                                                       ADF_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, AdfPriv_Calc_OutputRate( UT_ADF_PDM_CLK_HZ, 0u, ADF_FUNCTION_ACTIVE ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}

/* ============================== GAIN (CALCULATION) ========================= */

/**
 * \brief   AdfPriv_Calc_GainCode() returns the highest gain that keeps a full-scale input without a saturation.
 *
 * \par Expected results
 * - Sinc5, decimation 32, reshape filter: SCALE 39 (+9.5 dB, a full scale input of 2^25 stays below 22 bits).
 * - The same without the reshape filter: SCALE 43. A CIC output above the range of the search: the lowest gain (32).
 * - An unknown CIC order is handled as the first order: the highest gain.
 */
void Ut_Adf_CalcGainCode_FullScale_ReturnsHighestSafeGain( void )
{
#if defined(ADF1)
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SCALE_RESHAPE,
                              AdfPriv_Calc_GainCode( ADF_CIC_SINC5, UT_ADF_DECIMATION, ADF_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SCALE_PLAIN,
                              AdfPriv_Calc_GainCode( ADF_CIC_SINC5, UT_ADF_DECIMATION, ADF_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SCALE_LOWEST,
                              AdfPriv_Calc_GainCode( ADF_CIC_SINC5, UT_ADF_HUGE_DECIMATION, ADF_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SCALE_HIGHEST,
                              AdfPriv_Calc_GainCode( ADF_CIC_CNT, UT_ADF_SMALL_DECIMATION, ADF_FUNCTION_ACTIVE ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   AdfPriv_Get_ScaleCode() maps the gain steps to the SCALE field.
 *
 * \par Expected results
 * - Step 0 (the lowest gain) is 32, the last negative step 15 is 47, step 16 (0 dB) is 0, the highest step 40 is 24.
 */
void Ut_Adf_GetScaleCode_Steps_MapsToField( void )
{
#if defined(ADF1)
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SCALE_LOWEST, AdfPriv_Get_ScaleCode( 0u ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SCALE_LAST_NEGATIVE, AdfPriv_Get_ScaleCode( UT_ADF_STEP_LAST_NEGATIVE ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, AdfPriv_Get_ScaleCode( UT_ADF_STEP_ZERO_DB ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SCALE_HIGHEST, AdfPriv_Get_ScaleCode( UT_ADF_STEP_HIGHEST ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}

/* ============================== INITIALIZATION ============================= */

/**
 * \brief   Adf_Init() programs the clock generator and the PDM interface and enables the clock and the interrupt.
 *
 * \par Expected results
 * - ADF_REQUEST_OK, the PLL1Q kernel clock is enabled, the handler and the priority of the filter interrupt are
 *   registered.
 * - PROCDIV 2 and CCKDIV 1 (4.096 MHz processing clock, 2.048 MHz bit clock), both common clock pins are outputs, the
 *   clock 0 is enabled, the clock 1 is not, the clock generator is enabled and active.
 * - The interface is LF_MASTER (PDM) on the common clock 0 with the default STH, enabled and active.
 * - The filter and the detector stay stopped, a second Adf_Init() returns ADF_REQUEST_ERROR.
 */
void Ut_Adf_Init_PdmConfig_ProgramsClockAndInterface( void )
{
#if defined(ADF1)
    const adf_Config_t config = UtAdf_Get_Config();

    UtAdf_Init_Module( &config );

    TEST_ASSERT_EQUAL_UINT32( UT_ADF_PROCDIV_FIELD,
                              UtAdf_Field( ADF1->CKGCR, MDF_CKGCR_PROCDIV_Msk, MDF_CKGCR_PROCDIV_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_CCKDIV_FIELD,
                              UtAdf_Field( ADF1->CKGCR, MDF_CKGCR_CCKDIV_Msk, MDF_CKGCR_CCKDIV_Pos ) );
    TEST_ASSERT_BITS( ( MDF_CKGCR_CCK0DIR | MDF_CKGCR_CCK1DIR | MDF_CKGCR_CCK0EN | MDF_CKGCR_CCK1EN ),
                      ( MDF_CKGCR_CCK0DIR | MDF_CKGCR_CCK1DIR | MDF_CKGCR_CCK0EN ),
                      ADF1->CKGCR );
    TEST_ASSERT_BITS( ( MDF_CKGCR_CKGDEN | MDF_CKGCR_CKGACTIVE ),
                      ( MDF_CKGCR_CKGDEN | MDF_CKGCR_CKGACTIVE ),
                      ADF1->CKGCR );

    TEST_ASSERT_EQUAL_UINT32( 0u, UtAdf_Field( ADF1_Filter0->SITFCR, MDF_SITFCR_SITFMOD_Msk, MDF_SITFCR_SITFMOD_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, UtAdf_Field( ADF1_Filter0->SITFCR, MDF_SITFCR_SCKSRC_Msk, MDF_SITFCR_SCKSRC_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_STH_DEFAULT,
                              UtAdf_Field( ADF1_Filter0->SITFCR, MDF_SITFCR_STH_Msk, MDF_SITFCR_STH_Pos ) );
    TEST_ASSERT_BITS( ( MDF_SITFCR_SITFEN | MDF_SITFCR_SITFACTIVE ),
                      ( MDF_SITFCR_SITFEN | MDF_SITFCR_SITFACTIVE ),
                      ADF1_Filter0->SITFCR );

    TEST_ASSERT_BITS( MDF_DFLTCR_DFLTEN, 0u, ADF1_Filter0->DFLTCR );
    TEST_ASSERT_BITS( MDF_SADCR_SADEN, 0u, ADF1_Filter0->SADCR );
    TEST_ASSERT_NOT_NULL( (void *)utAdf_IsrHandler );
    TEST_ASSERT_EQUAL_UINT32( ADF_IRQ_PRIORITY_DEFAULT, utAdf_IrqPrio );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Init() rejects an invalid configuration before any access.
 *
 * \par Expected results
 * - A null pointer, an unknown kernel clock source or transfer mode, an unknown interface type or clock source, a
 *   PDM interface above its clock limit or with a common clock that is an input, a zero bit clock, a pin of another
 *   signal, a common clock pin of the other clock, an unknown clock direction, an invalid DMA channel in the DMA mode
 *   and an invalid detector configuration: ADF_REQUEST_ERROR without a call of the Rcc module.
 */
void Ut_Adf_Init_InvalidConfig_ReturnsErrorWithoutAccess( void )
{
#if defined(ADF1)
    adf_Config_t config = UtAdf_Get_Config();

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( ADF_NULL_PTR ) );

    config.KernelClkSource = ADF_KERNEL_CLK_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );

    config = UtAdf_Get_Config();
    config.XferMode = ADF_XFER_MODE_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );

    config = UtAdf_Get_Config();
    config.Sitf.Mode = ADF_SITF_MODE_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );

    config = UtAdf_Get_Config();
    config.Sitf.ClockSource = ADF_SITF_CLOCK_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );

    config = UtAdf_Get_Config();
    config.Sitf.ClockHz = UT_ADF_PDM_CLK_TOO_FAST_HZ;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );

    config = UtAdf_Get_Config();
    config.Sitf.ClockHz = 0u;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );

    config = UtAdf_Get_Config();
    config.Clock.CckMode[ ADF_CCK_0 ] = ADF_CCK_INPUT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );

    config = UtAdf_Get_Config();
    config.Clock.CckMode[ ADF_CCK_1 ] = ADF_CCK_MODE_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );

    config = UtAdf_Get_Config();
    config.SdPin = (adf_SdPin_t)ADF_CCK_PIN_0_PE2;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );

    config = UtAdf_Get_Config();
    config.CckPin[ ADF_CCK_0 ] = (adf_ClockPin_t)ADF_SD_PIN_0_PE4;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );

    config = UtAdf_Get_Config();
    config.CckPin[ ADF_CCK_0 ] = ADF_CCK_PIN_1_PE5;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );

    config = UtAdf_Get_Config();
    config.XferMode      = ADF_XFER_MODE_DMA;
    config.Dma.ChannelId = GPDMA_CHANNEL_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );

    config = UtAdf_Get_Config();
    config.Sad.Mode = ADF_SAD_MODE_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Init() deinitializes the module and returns an error when the clock generator does not become active.
 *
 * \par Expected results
 * - No hardware model: the active flag of the clock generator never comes, ADF_REQUEST_ERROR is returned.
 * - The kernel clock is disabled again, the module is not initialized (Adf_Deinit() returns an error).
 */
void Ut_Adf_Init_ClockNotActive_DeinitializesAndReturnsError( void )
{
#if defined(ADF1)
    const adf_Config_t config = UtAdf_Get_Config();

    UtAdf_Set_Mocks();
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Deinit() );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Init() deinitializes the module and returns an error when the interface does not keep its fields.
 *
 * \par Expected results
 * - A hardware model that clears the STH field: the read-back of the interface differs, ADF_REQUEST_ERROR.
 * - The kernel clock is disabled again, the module is not initialized.
 */
void Ut_Adf_Init_InterfaceReadBackDiffers_DeinitializesAndReturnsError( void )
{
#if defined(ADF1)
    const adf_Config_t config = UtAdf_Get_Config();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtAdf_HwModelSthNotKept ) );
    UtAdf_Set_Mocks();
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Deinit() );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Init() returns an error when the kernel clock cannot be enabled or is stopped, or the bus clock is slow.
 *
 * \par Expected results
 * - Rcc_Set_PeriphActive() fails: ADF_REQUEST_ERROR, the clock is released.
 * - A kernel clock of 0 Hz: ADF_REQUEST_ERROR.
 * - A bus clock slower than the processing clock: ADF_REQUEST_ERROR.
 */
void Ut_Adf_Init_ClockProblem_ReturnsError( void )
{
#if defined(ADF1)
    const adf_Config_t config = UtAdf_Get_Config();

    UtAdf_Set_Mocks();
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_ERROR );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );

    utAdf_KernelClk = 0u;
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );

    utAdf_KernelClk = UT_ADF_KERNEL_CLK_HZ;
    utAdf_BusClk    = UT_ADF_BUS_CLK_SLOW_HZ;
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Init() returns an error when the Nvic module rejects the interrupt of the filter.
 *
 * \par Expected results
 * - Nvic_Set_PeriphIrq_Active() fails: ADF_REQUEST_ERROR, the kernel clock is released, the module is not initialized.
 */
void Ut_Adf_Init_NvicRejectsInterrupt_DeinitializesAndReturnsError( void )
{
#if defined(ADF1)
    const adf_Config_t config = UtAdf_Get_Config();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtAdf_HwModel ) );
    Rcc_Get_PeriphClk_StubWithCallback( UtAdf_RccGetClkStub );
    Rcc_Get_ClkBusClk_StubWithCallback( UtAdf_RccGetBusClkStub );
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtAdf_NvicHandlerStub );
    Nvic_Set_PeriphIrq_Prio_StubWithCallback( UtAdf_NvicPrioStub );
    Nvic_Set_PeriphIrq_Active_IgnoreAndReturn( NVIC_REQUEST_ERROR );
    Nvic_Set_PeriphIrq_Inactive_IgnoreAndReturn( NVIC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Deinit() );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Init() configures the pins of the interface and of the common clock as alternate functions.
 *
 * \par Expected results
 * - A serial data pin and a common clock pin: two Gpio_Init() calls, the last one is the common clock pin (PE2, AF3,
 *   no pull, very high speed).
 */
void Ut_Adf_Init_Pins_ConfiguresAlternateFunctions( void )
{
#if defined(ADF1)
    adf_Config_t config = UtAdf_Get_Config();

    config.SdPin               = ADF_SD_PIN_0_PE4;
    config.CckPin[ ADF_CCK_0 ] = ADF_CCK_PIN_0_PE2;
    UtAdf_Init_Module( &config );

    TEST_ASSERT_EQUAL_UINT32( UT_ADF_PIN_CNT, utAdf_GpioInitCnt );
    TEST_ASSERT_EQUAL( GPIO_PORT_E, utAdf_GpioConfig.PortId );
    TEST_ASSERT_EQUAL( GPIO_PIN_ID_2, utAdf_GpioConfig.PinId );
    TEST_ASSERT_EQUAL( GPIO_ALT_FUNC_3, utAdf_GpioConfig.PinAltFunction );
    TEST_ASSERT_EQUAL( GPIO_PIN_MODE_ALTERNATE, utAdf_GpioConfig.PinMode );
    TEST_ASSERT_EQUAL( GPIO_PIN_PULL_NONE, utAdf_GpioConfig.PinPull );
    TEST_ASSERT_EQUAL( GPIO_PIN_SPEED_VERY_HIGH, utAdf_GpioConfig.PinSpeed );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Init() calculates the symbol threshold of a Manchester interface.
 *
 * \par Expected results
 * - 100 MHz kernel clock, 6 MHz symbol rate: processing clock 50 MHz, STH is 5 (RM0517 programming example).
 * - SITFMOD is 2 (rising edge is 0).
 * - Without a common clock output both common clock pins stay low (no clock enable bit).
 */
void Ut_Adf_Init_ManchesterInterface_ProgramsSymbolThreshold( void )
{
#if defined(ADF1)
    adf_Config_t config = UtAdf_Get_Config();

    config.Sitf.Mode    = ADF_SITF_MANCHESTER;
    config.Sitf.ClockHz = UT_ADF_MANCHESTER_CLK_HZ;
    utAdf_KernelClk     = UT_ADF_MANCHESTER_KERNEL_HZ;
    UtAdf_Init_Module( &config );

    TEST_ASSERT_EQUAL_UINT32( UT_ADF_STH_MANCHESTER,
                              UtAdf_Field( ADF1_Filter0->SITFCR, MDF_SITFCR_STH_Msk, MDF_SITFCR_STH_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SITFMOD_MANCHESTER,
                              UtAdf_Field( ADF1_Filter0->SITFCR, MDF_SITFCR_SITFMOD_Msk, MDF_SITFCR_SITFMOD_Pos ) );
    TEST_ASSERT_BITS( ( MDF_CKGCR_CCK0EN | MDF_CKGCR_CCK1EN ), 0u, ADF1->CKGCR );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Deinit() );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Init() rejects a Manchester symbol rate that the processing clock does not fit.
 *
 * \par Expected results
 * - 6 MHz symbol rate with the 12.288 MHz kernel clock: the processing clock cannot be 7 times the symbol rate,
 *   ADF_REQUEST_ERROR, the kernel clock is released.
 */
void Ut_Adf_Init_ManchesterRateTooHigh_ReturnsError( void )
{
#if defined(ADF1)
    adf_Config_t config = UtAdf_Get_Config();

    config.Sitf.Mode    = ADF_SITF_MANCHESTER;
    config.Sitf.ClockHz = UT_ADF_MANCHESTER_CLK_HZ;

    UtAdf_Set_Mocks();
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Deinit() stops the filter, the detector, the interface and the clock generator and releases the clock.
 *
 * \par Expected results
 * - ADF_REQUEST_OK, the clock generator, the interface, the filter and the detector enable bits are cleared, the
 *   interrupt of the filter is disabled, the kernel clock is released.
 * - A second Adf_Deinit() returns ADF_REQUEST_ERROR (the module is not initialized).
 */
void Ut_Adf_Deinit_Initialized_StopsHardwareAndClock( void )
{
#if defined(ADF1)
    const adf_Config_t config = UtAdf_Get_Config();

    UtAdf_Init_Module( &config );
    ADF1_Filter0->DFLTCR |= MDF_DFLTCR_DFLTEN;
    ADF1_Filter0->SADCR  |= MDF_SADCR_SADEN;
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Deinit() );
    TEST_ASSERT_BITS( ( MDF_CKGCR_CKGDEN | MDF_CKGCR_CCK0EN | MDF_CKGCR_CCK1EN ), 0u, ADF1->CKGCR );
    TEST_ASSERT_BITS( MDF_SITFCR_SITFEN, 0u, ADF1_Filter0->SITFCR );
    TEST_ASSERT_BITS( MDF_DFLTCR_DFLTEN, 0u, ADF1_Filter0->DFLTCR );
    TEST_ASSERT_BITS( MDF_SADCR_SADEN, 0u, ADF1_Filter0->SADCR );
    TEST_ASSERT_EQUAL_UINT32( 0u, ADF1_Filter0->DFLTIER );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Deinit() );
#else
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Deinit() );
#endif /* ADF1 */
}

/* ====================== SERIAL INTERFACE RECONFIGURATION =================== */

/**
 * \brief   Adf_Set_SitfConfig() programs an SPI interface on the common clock 1 and invalidates the filter.
 *
 * \par Expected results
 * - An SPI interface of 2.048 MHz on the common clock 1: ADF_REQUEST_OK, SITFMOD 1, SCKSRC 1, the default STH,
 *   enabled; the clock 1 is enabled and the clock 0 is not, PROCDIV 0 and CCKDIV 5.
 * - The filter has to be configured again: Adf_Get_OutputRate() returns ADF_REQUEST_ERROR until then.
 */
void Ut_Adf_Set_SitfConfig_NewInterface_ProgramsInterface( void )
{
#if defined(ADF1)
    adf_SitfConfig_t sitfConfig;
    adf_Frequency_Hz_t outputRate = 0u;

    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_OutputRate( &outputRate ) );

    sitfConfig.Mode        = ADF_SITF_SPI;
    sitfConfig.ClockSource = ADF_SITF_CLOCK_CCK1;
    sitfConfig.ClockHz     = UT_ADF_SPI_CLK_HZ;
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SitfConfig( &sitfConfig ) );

    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SITFMOD_SPI,
                              UtAdf_Field( ADF1_Filter0->SITFCR, MDF_SITFCR_SITFMOD_Msk, MDF_SITFCR_SITFMOD_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SCKSRC_CCK1,
                              UtAdf_Field( ADF1_Filter0->SITFCR, MDF_SITFCR_SCKSRC_Msk, MDF_SITFCR_SCKSRC_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_STH_DEFAULT,
                              UtAdf_Field( ADF1_Filter0->SITFCR, MDF_SITFCR_STH_Msk, MDF_SITFCR_STH_Pos ) );
    TEST_ASSERT_BITS( MDF_SITFCR_SITFEN, MDF_SITFCR_SITFEN, ADF1_Filter0->SITFCR );
    TEST_ASSERT_BITS( ( MDF_CKGCR_CCK0EN | MDF_CKGCR_CCK1EN ), MDF_CKGCR_CCK1EN, ADF1->CKGCR );
    TEST_ASSERT_EQUAL_UINT32( 0u, UtAdf_Field( ADF1->CKGCR, MDF_CKGCR_PROCDIV_Msk, MDF_CKGCR_PROCDIV_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_CCKDIV_FIELD_FAST,
                              UtAdf_Field( ADF1->CKGCR, MDF_CKGCR_CCKDIV_Msk, MDF_CKGCR_CCKDIV_Pos ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_OutputRate( &outputRate ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_SitfConfig() rejects a running filter, an enabled detector and an invalid parameter.
 *
 * \par Expected results
 * - Before Adf_Init() and for a null pointer: ADF_REQUEST_ERROR.
 * - A running filter, an enabled detector, an unknown interface type and an interface that is not valid for the
 *   common clock (PDM on a clock that is an input): ADF_REQUEST_ERROR, the interface register is not changed.
 */
void Ut_Adf_Set_SitfConfig_FilterRunningOrBadParameter_ReturnsError( void )
{
#if defined(ADF1)
    adf_SitfConfig_t sitfConfig;

    sitfConfig.Mode        = ADF_SITF_SPI;
    sitfConfig.ClockSource = ADF_SITF_CLOCK_CCK1;
    sitfConfig.ClockHz     = UT_ADF_SPI_CLK_HZ;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SitfConfig( &sitfConfig ) );

    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SitfConfig( ADF_NULL_PTR ) );

    UtAdf_Set_FilterRunning();
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SitfConfig( &sitfConfig ) );
    ADF1_Filter0->DFLTCR = 0u;

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadActive() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStop() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SitfConfig( &sitfConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadInactive() );

    sitfConfig.Mode = ADF_SITF_MODE_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SitfConfig( &sitfConfig ) );
    sitfConfig.Mode = ADF_SITF_PDM;
    TEST_ASSERT_EQUAL_UINT32( 0u, UtAdf_Field( ADF1_Filter0->SITFCR, MDF_SITFCR_SITFMOD_Msk, MDF_SITFCR_SITFMOD_Pos ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_ClockConfig() changes the dividers for a higher lowest processing clock.
 *
 * \par Expected results
 * - Lowest processing clock 8.192 MHz with the 2.048 MHz PDM interface: PROCDIV 0 and CCKDIV 5 (12.288 MHz
 *   processing clock, ratio 6), ADF_REQUEST_OK.
 * - A null pointer, a request before Adf_Init() and a clock direction that does not exist: ADF_REQUEST_ERROR.
 */
void Ut_Adf_Set_ClockConfig_MinProcClock_ChangesDividers( void )
{
#if defined(ADF1)
    adf_ClockConfig_t clockConfig;

    clockConfig.MinProcClockHz        = UT_ADF_MIN_PROC_HZ;
    clockConfig.CckMode[ ADF_CCK_0 ]  = ADF_CCK_OUTPUT;
    clockConfig.CckMode[ ADF_CCK_1 ]  = ADF_CCK_OUTPUT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_ClockConfig( &clockConfig ) );

    UtAdf_Init_Pdm();
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_ClockConfig( ADF_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_ClockConfig( &clockConfig ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, UtAdf_Field( ADF1->CKGCR, MDF_CKGCR_PROCDIV_Msk, MDF_CKGCR_PROCDIV_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_CCKDIV_FIELD_FAST,
                              UtAdf_Field( ADF1->CKGCR, MDF_CKGCR_CCKDIV_Msk, MDF_CKGCR_CCKDIV_Pos ) );

    clockConfig.CckMode[ ADF_CCK_1 ] = ADF_CCK_MODE_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_ClockConfig( &clockConfig ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_ClockConfig() rejects a bus clock that is slower than the new processing clock.
 *
 * \par Expected results
 * - 1 MHz bus clock and a lowest processing clock of 8.192 MHz: ADF_REQUEST_ERROR, the clock generator is not changed.
 */
void Ut_Adf_Set_ClockConfig_BusClockSlow_ReturnsError( void )
{
#if defined(ADF1)
    adf_ClockConfig_t clockConfig;

    UtAdf_Init_Pdm();
    clockConfig.MinProcClockHz       = UT_ADF_MIN_PROC_HZ;
    clockConfig.CckMode[ ADF_CCK_0 ] = ADF_CCK_OUTPUT;
    clockConfig.CckMode[ ADF_CCK_1 ] = ADF_CCK_OUTPUT;
    utAdf_BusClk                     = UT_ADF_BUS_CLK_SLOW_HZ;

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_ClockConfig( &clockConfig ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_PROCDIV_FIELD,
                              UtAdf_Field( ADF1->CKGCR, MDF_CKGCR_PROCDIV_Msk, MDF_CKGCR_PROCDIV_Pos ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}

/* ============================ FILTER CONFIGURATION ========================= */

/**
 * \brief   Adf_Set_FilterConfig() programs the audio configuration and calculates the output rate.
 *
 * \par Expected results
 * - 2.048 MHz bitstream, 16 kHz, Sinc5, reshape filter, high-pass 0.00125, automatic gain, rising edge: ADF_REQUEST_OK.
 * - MCICD 31 (decimation 32), CICMOD 5, SCALE 39, the bitstream matrix selects the rising edge, the reshape filter and
 *   the high-pass filter are used (corner code 1), Adf_Get_OutputRate() returns 16 kHz.
 */
void Ut_Adf_Set_FilterConfig_AudioConfig_ProgramsRegisters( void )
{
#if defined(ADF1)
    adf_Frequency_Hz_t outputRate = 0u;

    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();

    TEST_ASSERT_EQUAL_UINT32( UT_ADF_MCICD_FIELD,
                              UtAdf_Field( ADF1_Filter0->DFLTCICR, MDF_DFLTCICR_MCICD_Msk, MDF_DFLTCICR_MCICD_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_CICMOD_SINC5,
                              UtAdf_Field( ADF1_Filter0->DFLTCICR, MDF_DFLTCICR_CICMOD_Msk, MDF_DFLTCICR_CICMOD_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SCALE_RESHAPE,
                              UtAdf_Field( ADF1_Filter0->DFLTCICR, MDF_DFLTCICR_SCALE_Msk, MDF_DFLTCICR_SCALE_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( 0u,
                              UtAdf_Field( ADF1_Filter0->DFLTCICR, MDF_DFLTCICR_DATSRC_Msk, MDF_DFLTCICR_DATSRC_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, UtAdf_Field( ADF1_Filter0->BSMXCR, MDF_BSMXCR_BSSEL_Msk, MDF_BSMXCR_BSSEL_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( 1u,
                              UtAdf_Field( ADF1_Filter0->DFLTRSFR, MDF_DFLTRSFR_HPFC_Msk, MDF_DFLTRSFR_HPFC_Pos ) );
    TEST_ASSERT_BITS( ( MDF_DFLTRSFR_HPFBYP | MDF_DFLTRSFR_RSFLTBYP | MDF_DFLTRSFR_RSFLTD ),
                      0u,
                      ADF1_Filter0->DFLTRSFR );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_OutputRate( &outputRate ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_OUTPUT_RATE_HZ, outputRate );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_FilterConfig() bypasses the reshape and the high-pass filter and selects the falling edge.
 *
 * \par Expected results
 * - Sinc4, 32 kHz, no reshape filter, no high-pass filter, gain -6 dB, falling edge: MCICD 63, CICMOD 4, SCALE 46,
 *   both bypass bits set, the bitstream matrix selects the falling edge, the output rate is 32 kHz.
 */
void Ut_Adf_Set_FilterConfig_PlainCicFallingEdge_BypassesStages( void )
{
#if defined(ADF1)
    adf_FilterConfig_t config = UtAdf_Get_FilterConfig();
    adf_Frequency_Hz_t outputRate = 0u;

    config.Input      = ADF_INPUT_SITF_FALLING;
    config.OutputRate = UT_ADF_OUTPUT_RATE_PLAIN_HZ;
    config.CicOrder   = ADF_CIC_SINC4;
    config.Reshape    = ADF_FUNCTION_INACTIVE;
    config.HighPass   = ADF_HIGHPASS_OFF;
    config.Gain       = UT_ADF_GAIN_MINUS_6_DB;

    UtAdf_Init_Pdm();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &config ) );

    TEST_ASSERT_EQUAL_UINT32( UT_ADF_MCICD_PLAIN_FIELD,
                              UtAdf_Field( ADF1_Filter0->DFLTCICR, MDF_DFLTCICR_MCICD_Msk, MDF_DFLTCICR_MCICD_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_CICMOD_SINC4,
                              UtAdf_Field( ADF1_Filter0->DFLTCICR, MDF_DFLTCICR_CICMOD_Msk, MDF_DFLTCICR_CICMOD_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SCALE_MINUS_6_DB,
                              UtAdf_Field( ADF1_Filter0->DFLTCICR, MDF_DFLTCICR_SCALE_Msk, MDF_DFLTCICR_SCALE_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, UtAdf_Field( ADF1_Filter0->BSMXCR, MDF_BSMXCR_BSSEL_Msk, MDF_BSMXCR_BSSEL_Pos ) );
    TEST_ASSERT_BITS( ( MDF_DFLTRSFR_HPFBYP | MDF_DFLTRSFR_RSFLTBYP ),
                      ( MDF_DFLTRSFR_HPFBYP | MDF_DFLTRSFR_RSFLTBYP ),
                      ADF1_Filter0->DFLTRSFR );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_OutputRate( &outputRate ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_OUTPUT_RATE_PLAIN_HZ, outputRate );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_FilterConfig() rejects an invalid configuration before a register is written.
 *
 * \par Expected results
 * - A null pointer, an unknown input, CIC order, high-pass corner, resolution, acquisition mode, trigger source and
 *   edge, a reshape state that does not exist, a tolerance above 1000, a zero output rate and a gain below the
 *   lowest step: ADF_REQUEST_ERROR, the CIC and the reshape registers keep their pattern.
 */
void Ut_Adf_Set_FilterConfig_InvalidConfig_ReturnsErrorWithoutWrite( void )
{
#if defined(ADF1)
    adf_FilterConfig_t config;

    UtAdf_Init_Pdm();
    ADF1_Filter0->DFLTCICR = UT_ADF_REG_PATTERN;
    ADF1_Filter0->DFLTRSFR = UT_ADF_REG_PATTERN;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( ADF_NULL_PTR ) );

    config = UtAdf_Get_FilterConfig();
    config.Input = ADF_INPUT_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &config ) );

    config = UtAdf_Get_FilterConfig();
    config.CicOrder = ADF_CIC_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &config ) );

    config = UtAdf_Get_FilterConfig();
    config.HighPass = ADF_HIGHPASS_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &config ) );

    config = UtAdf_Get_FilterConfig();
    config.Resolution = ADF_RESOLUTION_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &config ) );

    config = UtAdf_Get_FilterConfig();
    config.AcqMode = ADF_ACQ_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &config ) );

    config = UtAdf_Get_FilterConfig();
    config.TriggerSrc = ADF_TRIGGER_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &config ) );

    config = UtAdf_Get_FilterConfig();
    config.TriggerEdge = ADF_TRIGGER_EDGE_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &config ) );

    config = UtAdf_Get_FilterConfig();
    config.Reshape = (adf_FunctionState_t)( ADF_FUNCTION_ACTIVE + 1u );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &config ) );

    config = UtAdf_Get_FilterConfig();
    config.RateTolerance = UT_ADF_TOLERANCE_ABOVE_MAX;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &config ) );

    config = UtAdf_Get_FilterConfig();
    config.OutputRate = 0u;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &config ) );

    config = UtAdf_Get_FilterConfig();
    config.Gain = UT_ADF_GAIN_TOO_LOW;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &config ) );

    TEST_ASSERT_EQUAL_HEX32( UT_ADF_REG_PATTERN, ADF1_Filter0->DFLTCICR );
    TEST_ASSERT_EQUAL_HEX32( UT_ADF_REG_PATTERN, ADF1_Filter0->DFLTRSFR );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_FilterConfig() rejects a rate outside of the tolerance, a processing clock that is too slow for the
 *          reshape filter, a running filter and a bitstream matrix that stays active.
 *
 * \par Expected results
 * - 100 kHz with the widest tolerance: the reshape filter would be overrun (the processing clock is too slow).
 * - A running filter and a hardware model that keeps the bitstream matrix active: ADF_REQUEST_ERROR.
 * - A request before Adf_Init(): ADF_REQUEST_ERROR.
 */
void Ut_Adf_Set_FilterConfig_ClockTooSlowOrFilterRunning_ReturnsError( void )
{
#if defined(ADF1)
    adf_FilterConfig_t config = UtAdf_Get_FilterConfig();

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &config ) );

    UtAdf_Init_Pdm();
    config.OutputRate    = UT_ADF_FAST_OUTPUT_RATE_HZ;
    config.RateTolerance = UT_ADF_TOLERANCE_WIDE;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &config ) );

    config = UtAdf_Get_FilterConfig();
    config.OutputRate = UT_ADF_OUTPUT_RATE_OFF_HZ;
    config.RateTolerance = UT_ADF_TOLERANCE_LOW;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &config ) );

    config = UtAdf_Get_FilterConfig();
    UtAdf_Set_FilterRunning();
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &config ) );
    ADF1_Filter0->DFLTCR = 0u;

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtAdf_HwModelBsmxStuck ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &config ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   The filter access functions need an initialized module and a configured filter.
 *
 * \par Expected results
 * - Before Adf_Init(): Adf_Get_OutputRate(), Adf_Set_Gain(), Adf_Set_AcquisitionStart() and
 *   Adf_Get_FilterState() return ADF_REQUEST_ERROR.
 * - Before Adf_Set_FilterConfig(): Adf_Get_OutputRate(), Adf_Set_Gain(), Adf_Set_AcquisitionStart(),
 *   Adf_Set_StreamStart() and Adf_Set_SadActive() return ADF_REQUEST_ERROR; the output pointer is checked.
 */
void Ut_Adf_FilterAccess_NotInitializedOrNotConfigured_ReturnsError( void )
{
#if defined(ADF1)
    adf_Frequency_Hz_t        outputRate  = UT_ADF_SENTINEL;
    adf_FilterState_t         filterState = ADF_FILTER_STATE_CNT;
    const adf_StreamRequest_t request     = UtAdf_Get_StreamRequest( ADF_BUFFER_ONESHOT );

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_OutputRate( &outputRate ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_Gain( 0 ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_AcquisitionStart() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_FilterState( &filterState ) );

    UtAdf_Init_Pdm();
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_OutputRate( &outputRate ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_OutputRate( ADF_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_Gain( 0 ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_AcquisitionStart() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_StreamStart( &request ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadActive() );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SENTINEL, outputRate );
    TEST_ASSERT_EQUAL( ADF_FILTER_STATE_CNT, filterState );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_Gain() writes the SCALE field for a gain step and for the automatic gain.
 *
 * \par Expected results
 * - -6.0 dB: SCALE 46. -6.5 dB: the lower step -8.5 dB, SCALE 45. The automatic gain: SCALE 39.
 * - A gain below the lowest step: ADF_REQUEST_ERROR, the field keeps its value.
 * - A hardware model that does not keep the SCALE field: ADF_REQUEST_ERROR (the new gain was ignored).
 */
void Ut_Adf_Set_Gain_StepAndAuto_WritesScale( void )
{
#if defined(ADF1)
    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_Gain( UT_ADF_GAIN_MINUS_6_DB ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SCALE_MINUS_6_DB,
                              UtAdf_Field( ADF1_Filter0->DFLTCICR, MDF_DFLTCICR_SCALE_Msk, MDF_DFLTCICR_SCALE_Pos ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_Gain( UT_ADF_GAIN_BETWEEN_STEPS ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SCALE_MINUS_8_5_DB,
                              UtAdf_Field( ADF1_Filter0->DFLTCICR, MDF_DFLTCICR_SCALE_Msk, MDF_DFLTCICR_SCALE_Pos ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_Gain( ADF_GAIN_AUTO ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SCALE_RESHAPE,
                              UtAdf_Field( ADF1_Filter0->DFLTCICR, MDF_DFLTCICR_SCALE_Msk, MDF_DFLTCICR_SCALE_Pos ) );

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_Gain( UT_ADF_GAIN_TOO_LOW ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SCALE_RESHAPE,
                              UtAdf_Field( ADF1_Filter0->DFLTCICR, MDF_DFLTCICR_SCALE_Msk, MDF_DFLTCICR_SCALE_Pos ) );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtAdf_HwModelScaleNotKept ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_Gain( UT_ADF_GAIN_MINUS_6_DB ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}

/* =============================== ACQUISITION =============================== */

/**
 * \brief   Adf_Set_AcquisitionStart() programs the control register and enables the filter.
 *
 * \par Expected results
 * - A continuous acquisition without a trigger and without a discard: ACQMOD 0, TRGSRC 0, no DMA request, the filter is
 *   enabled and active, Adf_Get_FilterState() is waiting (the run flag is not set by the model).
 * - The status flags are cleared (every flag of the module is written), the error interrupts of the acquisition are
 *   enabled (reshape overrun, saturation), no clock absence interrupt for the PDM interface.
 */
void Ut_Adf_Set_AcquisitionStart_Continuous_EnablesFilter( void )
{
#if defined(ADF1)
    adf_FilterState_t filterState = ADF_FILTER_STATE_CNT;

    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStart() );

    TEST_ASSERT_EQUAL_UINT32( 0u, UtAdf_Field( ADF1_Filter0->DFLTCR, MDF_DFLTCR_ACQMOD_Msk, MDF_DFLTCR_ACQMOD_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, UtAdf_Field( ADF1_Filter0->DFLTCR, MDF_DFLTCR_TRGSRC_Msk, MDF_DFLTCR_TRGSRC_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, UtAdf_Field( ADF1_Filter0->DFLTCR, MDF_DFLTCR_NBDIS_Msk, MDF_DFLTCR_NBDIS_Pos ) );
    TEST_ASSERT_BITS( ( MDF_DFLTCR_DMAEN | MDF_DFLTCR_DFLTEN | MDF_DFLTCR_DFLTACTIVE ),
                      ( MDF_DFLTCR_DFLTEN | MDF_DFLTCR_DFLTACTIVE ),
                      ADF1_Filter0->DFLTCR );
    TEST_ASSERT_EQUAL_HEX32( UT_ADF_ISR_CLEAR_ALL, ADF1_Filter0->DFLTISR );
    TEST_ASSERT_EQUAL_HEX32( ( MDF_DFLTIER_RFOVRIE | MDF_DFLTIER_SATIE ), ADF1_Filter0->DFLTIER );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_FilterState( &filterState ) );
    TEST_ASSERT_EQUAL( ADF_FILTER_STATE_WAITING, filterState );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_AcquisitionStart() programs the acquisition mode, the trigger and the discarded samples.
 *
 * \par Expected results
 * - Single acquisition with the trigger on the falling edge of the EXTI line 15 and 3 discarded samples: ACQMOD 3
 *   (synchronous single), TRGSRC 2, TRGSENS 1, NBDIS 3.
 * - Single acquisition without a trigger: ACQMOD 1 (asynchronous single), the trigger edge is not used (TRGSENS 0).
 * - Continuous acquisition with a trigger on the rising edge: ACQMOD 2 (synchronous continuous), TRGSENS 0.
 */
void Ut_Adf_Set_AcquisitionStart_ModesAndTrigger_ProgramsControl( void )
{
#if defined(ADF1)
    adf_FilterConfig_t config = UtAdf_Get_FilterConfig();

    UtAdf_Init_Pdm();

    config.AcqMode     = ADF_ACQ_SINGLE;
    config.TriggerSrc  = ADF_TRIGGER_EXTI15;
    config.TriggerEdge = ADF_TRIGGER_EDGE_FALLING;
    config.DiscardCnt  = UT_ADF_DISCARD_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &config ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStart() );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_ACQMOD_SYNC_SINGLE,
                              UtAdf_Field( ADF1_Filter0->DFLTCR, MDF_DFLTCR_ACQMOD_Msk, MDF_DFLTCR_ACQMOD_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_TRGSRC_EXTI15,
                              UtAdf_Field( ADF1_Filter0->DFLTCR, MDF_DFLTCR_TRGSRC_Msk, MDF_DFLTCR_TRGSRC_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, UtAdf_Field( ADF1_Filter0->DFLTCR, MDF_DFLTCR_TRGSENS_Msk, MDF_DFLTCR_TRGSENS_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_DISCARD_CNT,
                              UtAdf_Field( ADF1_Filter0->DFLTCR, MDF_DFLTCR_NBDIS_Msk, MDF_DFLTCR_NBDIS_Pos ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStop() );

    config.TriggerSrc = ADF_TRIGGER_NONE;
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &config ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStart() );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_ACQMOD_ASYNC_SINGLE,
                              UtAdf_Field( ADF1_Filter0->DFLTCR, MDF_DFLTCR_ACQMOD_Msk, MDF_DFLTCR_ACQMOD_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( 0u,
                              UtAdf_Field( ADF1_Filter0->DFLTCR, MDF_DFLTCR_TRGSRC_Msk, MDF_DFLTCR_TRGSRC_Pos ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStop() );

    config.AcqMode     = ADF_ACQ_CONTINUOUS;
    config.TriggerSrc  = ADF_TRIGGER_EXTI15;
    config.TriggerEdge = ADF_TRIGGER_EDGE_RISING;
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &config ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStart() );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_ACQMOD_SYNC_CONTINUOUS,
                              UtAdf_Field( ADF1_Filter0->DFLTCR, MDF_DFLTCR_ACQMOD_Msk, MDF_DFLTCR_ACQMOD_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, UtAdf_Field( ADF1_Filter0->DFLTCR, MDF_DFLTCR_TRGSENS_Msk, MDF_DFLTCR_TRGSENS_Pos ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_AcquisitionStart() rejects a filter that is running and a control register that is not accepted.
 *
 * \par Expected results
 * - A running filter (and a second start): ADF_REQUEST_ERROR.
 * - A filter that never becomes active (no hardware model): ADF_REQUEST_ERROR, the interrupts stay disabled.
 */
void Ut_Adf_Set_AcquisitionStart_RunningOrNotActive_ReturnsError( void )
{
#if defined(ADF1)
    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStart() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_AcquisitionStart() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStop() );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelInactive() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_AcquisitionStart() );
    TEST_ASSERT_EQUAL_HEX32( 0u, ADF1_Filter0->DFLTIER );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_AcquisitionStart() enables the clock absence interrupt for a serial interface that is not PDM.
 *
 * \par Expected results
 * - The SPI interface: the interrupt enable register has the clock absence interrupt besides the reshape overrun and
 *   the saturation interrupts.
 */
void Ut_Adf_Set_AcquisitionStart_SpiInterface_EnablesClockAbsenceInterrupt( void )
{
#if defined(ADF1)
    adf_Config_t config = UtAdf_Get_Config();

    config.Sitf.Mode = ADF_SITF_SPI;
    UtAdf_Init_Module( &config );
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStart() );
    TEST_ASSERT_EQUAL_HEX32( ( MDF_DFLTIER_RFOVRIE | MDF_DFLTIER_SATIE | MDF_DFLTIER_CKABIE ),
                             ADF1_Filter0->DFLTIER );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_AcquisitionStop() disables the filter and the interrupts of the acquisition.
 *
 * \par Expected results
 * - A running filter: ADF_REQUEST_OK, the enable and the active bits are cleared, the interrupt enable register is 0,
 *   Adf_Get_FilterState() is stopped; the filter can be configured again.
 * - Before Adf_Init(): ADF_REQUEST_ERROR. A filter that does not stop (the active flag stays): ADF_REQUEST_ERROR.
 */
void Ut_Adf_Set_AcquisitionStop_Running_DisablesFilter( void )
{
#if defined(ADF1)
    adf_FilterState_t filterState = ADF_FILTER_STATE_CNT;

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_AcquisitionStop() );

    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStart() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStop() );
    TEST_ASSERT_BITS( ( MDF_DFLTCR_DFLTEN | MDF_DFLTCR_DFLTACTIVE ), 0u, ADF1_Filter0->DFLTCR );
    TEST_ASSERT_EQUAL_HEX32( 0u, ADF1_Filter0->DFLTIER );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_FilterState( &filterState ) );
    TEST_ASSERT_EQUAL( ADF_FILTER_STATE_STOPPED, filterState );
    UtAdf_Configure_Filter();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelInactive() );
    ADF1_Filter0->DFLTCR = MDF_DFLTCR_DFLTACTIVE;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_AcquisitionStop() );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Get_Sample() returns the oldest sample of the FIFO masked by the resolution.
 *
 * \par Expected results
 * - The FIFO is not empty: the 24 bit resolution returns the word without the lower 8 bits, the 16 bit resolution
 *   clears the lower 16 bits.
 * - An empty FIFO, a null pointer, an armed stream, a filter without a configuration: ADF_REQUEST_ERROR.
 */
void Ut_Adf_Get_Sample_Fifo_ReturnsMaskedSampleOrError( void )
{
#if defined(ADF1)
    adf_FilterConfig_t        config  = UtAdf_Get_FilterConfig();
    const adf_StreamRequest_t request = UtAdf_Get_StreamRequest( ADF_BUFFER_ONESHOT );
    adf_Sample_t              sample  = 0;

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_Sample( &sample ) );
    UtAdf_Init_Pdm();
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_Sample( &sample ) );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &config ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_Sample( &sample ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_Sample( ADF_NULL_PTR ) );

    ADF1_Filter0->DFLTISR = MDF_DFLTISR_RXNEF;
    ADF1_Filter0->DFLTDR  = UT_ADF_SAMPLE_WORD;
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_Sample( &sample ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADF_SAMPLE_WORD, (uint32_t)sample );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStart( &request ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_Sample( &sample ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStop() );

    config.Resolution = ADF_RESOLUTION_16;
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &config ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_Sample( &sample ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADF_SAMPLE_WORD_16, (uint32_t)sample );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Get_FilterState() reports stopped, waiting for a trigger and running.
 *
 * \par Expected results
 * - No enable bit: stopped. The filter is enabled (active) without the run flag: waiting. With the run flag: running.
 * - A null pointer and a call before Adf_Init(): ADF_REQUEST_ERROR.
 */
void Ut_Adf_Get_FilterState_Flags_ReturnsState( void )
{
#if defined(ADF1)
    adf_FilterState_t filterState = ADF_FILTER_STATE_CNT;

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_FilterState( &filterState ) );
    UtAdf_Init_Pdm();
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_FilterState( ADF_NULL_PTR ) );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_FilterState( &filterState ) );
    TEST_ASSERT_EQUAL( ADF_FILTER_STATE_STOPPED, filterState );

    ADF1_Filter0->DFLTCR = MDF_DFLTCR_DFLTEN;
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_FilterState( &filterState ) );
    TEST_ASSERT_EQUAL( ADF_FILTER_STATE_WAITING, filterState );

    UtAdf_Set_FilterRunning();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_FilterState( &filterState ) );
    TEST_ASSERT_EQUAL( ADF_FILTER_STATE_RUNNING, filterState );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}

/* ================================= STREAMING =============================== */

/**
 * \brief   A one shot stream of the POLL mode is filled by Adf_Task() and ends when the buffer is full.
 *
 * \par Expected results
 * - Adf_Set_StreamStart() enables the FIFO overrun interrupt only (no threshold interrupt in the POLL mode).
 * - Adf_Task() reads the FIFO: every sample of the buffer is the word, the half callback was called once at the second
 *   sample, the end of buffer callback once, the overrun interrupt is disabled.
 * - A second Adf_Task() does nothing (no stream is armed).
 */
void Ut_Adf_Set_StreamStart_PollOneShot_FillsBufferAndEnds( void )
{
#if defined(ADF1)
    const adf_StreamRequest_t request = UtAdf_Get_StreamRequest( ADF_BUFFER_ONESHOT );

    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStart( &request ) );
    TEST_ASSERT_BITS( ( MDF_DFLTIER_DOVRIE | MDF_DFLTIER_FTHIE ), MDF_DFLTIER_DOVRIE, ADF1_Filter0->DFLTIER );

    ADF1_Filter0->DFLTISR = MDF_DFLTISR_RXNEF;
    ADF1_Filter0->DFLTDR  = UT_ADF_STREAM_WORD;
    Adf_Task();

    for( uint32_t idx = 0u; UT_ADF_STREAM_CNT > idx; idx++ )
    {
        TEST_ASSERT_EQUAL_HEX32( UT_ADF_STREAM_WORD, (uint32_t)utAdf_StreamBuffer[ idx ] );
    }

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdf_HalfCnt );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_STREAM_HALF_CNT, utAdf_HalfStored );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdf_CompleteCnt );
    TEST_ASSERT_BITS( MDF_DFLTIER_DOVRIE, 0u, ADF1_Filter0->DFLTIER );

    Adf_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdf_CompleteCnt );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   A circular stream of the POLL mode starts again at the beginning of the buffer.
 *
 * \par Expected results
 * - One Adf_Task() reads at most 16 samples of the FIFO: the 4 sample buffer is complete 4 times, the half callback was
 *   called once per buffer (4 times).
 * - The stream stays armed (the overrun interrupt stays enabled).
 */
void Ut_Adf_Set_StreamStart_PollCircular_WrapsAndReports( void )
{
#if defined(ADF1)
    const adf_StreamRequest_t request = UtAdf_Get_StreamRequest( ADF_BUFFER_CIRCULAR );

    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStart( &request ) );

    ADF1_Filter0->DFLTISR = MDF_DFLTISR_RXNEF;
    ADF1_Filter0->DFLTDR  = UT_ADF_STREAM_WORD;
    Adf_Task();

    TEST_ASSERT_EQUAL_UINT32( UT_ADF_DRAIN_MAX / UT_ADF_STREAM_CNT, utAdf_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_DRAIN_MAX / UT_ADF_STREAM_CNT, utAdf_HalfCnt );
    TEST_ASSERT_BITS( MDF_DFLTIER_DOVRIE, MDF_DFLTIER_DOVRIE, ADF1_Filter0->DFLTIER );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   A stream of the ISR mode is filled by the interrupt of the filter, Adf_Task() does not read it.
 *
 * \par Expected results
 * - Adf_Set_StreamStart() enables the FIFO threshold and overrun interrupts.
 * - Adf_Task() does not read the FIFO; the interrupt handler with the threshold flag fills the buffer and calls the end
 *   of buffer callback.
 * - The 16 bit resolution clears the lower 16 bits of the samples.
 */
void Ut_Adf_Set_StreamStart_IsrMode_EnablesThresholdInterruptAndFillsBuffer( void )
{
#if defined(ADF1)
    adf_Config_t              config  = UtAdf_Get_Config();
    adf_FilterConfig_t        filter  = UtAdf_Get_FilterConfig();
    const adf_StreamRequest_t request = UtAdf_Get_StreamRequest( ADF_BUFFER_ONESHOT );

    config.XferMode   = ADF_XFER_MODE_ISR;
    filter.Resolution = ADF_RESOLUTION_16;
    UtAdf_Init_Module( &config );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &filter ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStart( &request ) );
    TEST_ASSERT_BITS( ( MDF_DFLTIER_DOVRIE | MDF_DFLTIER_FTHIE ),
                      ( MDF_DFLTIER_DOVRIE | MDF_DFLTIER_FTHIE ),
                      ADF1_Filter0->DFLTIER );

    ADF1_Filter0->DFLTISR = ( MDF_DFLTISR_FTHF | MDF_DFLTISR_RXNEF );
    ADF1_Filter0->DFLTDR  = UT_ADF_SAMPLE_WORD;
    Adf_Task();
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdf_CompleteCnt );

    TEST_ASSERT_NOT_NULL( (void *)utAdf_IsrHandler );
    utAdf_IsrHandler();
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdf_CompleteCnt );
    TEST_ASSERT_EQUAL_HEX32( UT_ADF_SAMPLE_WORD_16, (uint32_t)utAdf_StreamBuffer[ 0u ] );
    TEST_ASSERT_EQUAL_HEX32( UT_ADF_SAMPLE_WORD_16, (uint32_t)utAdf_StreamBuffer[ UT_ADF_STREAM_CNT - 1u ] );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_StreamStart() rejects an invalid request and Adf_Set_StreamStop() an unarmed stream.
 *
 * \par Expected results
 * - A null request, a null buffer, a buffer of one sample or more than 16383 samples, an unknown buffer mode, a filter
 *   without a configuration and an armed stream: ADF_REQUEST_ERROR.
 * - Adf_Set_StreamStop() stops an armed stream (ADF_REQUEST_OK, the interrupt is disabled), the next stop and a stop
 *   before Adf_Init() return ADF_REQUEST_ERROR.
 * - A stream can be armed while the filter runs.
 */
void Ut_Adf_Set_StreamStart_InvalidRequest_ReturnsError( void )
{
#if defined(ADF1)
    adf_StreamRequest_t request = UtAdf_Get_StreamRequest( ADF_BUFFER_ONESHOT );

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_StreamStart( &request ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_StreamStop() );
    UtAdf_Init_Pdm();

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_StreamStart( &request ) );
    UtAdf_Configure_Filter();

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_StreamStart( ADF_NULL_PTR ) );
    request.Buffer = ADF_NULL_PTR;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_StreamStart( &request ) );

    request = UtAdf_Get_StreamRequest( ADF_BUFFER_ONESHOT );
    request.SampleCnt = 1u;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_StreamStart( &request ) );
    request.SampleCnt = ADF_STREAM_SAMPLE_CNT_MAX + 1u;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_StreamStart( &request ) );
    request = UtAdf_Get_StreamRequest( ADF_BUFFER_MODE_CNT );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_StreamStart( &request ) );

    request = UtAdf_Get_StreamRequest( ADF_BUFFER_ONESHOT );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStart( &request ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_StreamStart( &request ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStop() );
    TEST_ASSERT_BITS( MDF_DFLTIER_DOVRIE, 0u, ADF1_Filter0->DFLTIER );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_StreamStop() );

    UtAdf_Set_FilterRunning();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStart( &request ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   A stream of the DMA mode arms the Gpdma channel of the filter and the acquisition enables the DMA request.
 *
 * \par Expected results
 * - The channel 0 of the GPDMA1 is configured: peripheral to memory, the request line 150, 32 bit data, the source is
 *   the data register of the filter (static address), the destination is the buffer (incremented), the block is the
 *   buffer in bytes, the callbacks of the filter are registered.
 * - The interrupt and the channel are enabled; after the start of the acquisition the DMA request bit is set.
 */
void Ut_Adf_Set_StreamStart_DmaMode_ConfiguresChannel( void )
{
#if defined(ADF1)
    UtAdf_Start_DmaStream( ADF_BUFFER_ONESHOT );

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdf_DmaInitCnt );
    TEST_ASSERT_EQUAL( GPDMA_PERIPH_1, utAdf_DmaConfig.PeriphId );
    TEST_ASSERT_EQUAL( GPDMA_CHANNEL_0, utAdf_DmaConfig.ChannelId );
    TEST_ASSERT_EQUAL( GPDMA_DIR_PERIPH_TO_MEMORY, utAdf_DmaXfer.Direction );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_DMA_REQUEST_FLT0, (uint32_t)utAdf_DmaXfer.RequestSource );
    TEST_ASSERT_EQUAL( GPDMA_DATA_SIZE_32BITS, utAdf_DmaXfer.SourceDataSize );
    TEST_ASSERT_EQUAL( GPDMA_DATA_SIZE_32BITS, utAdf_DmaXfer.DestinationDataSize );
    TEST_ASSERT_EQUAL( GPDMA_ADDR_STATIC, utAdf_DmaXfer.SourceAddrMode );
    TEST_ASSERT_EQUAL( GPDMA_ADDR_INCREMENT, utAdf_DmaXfer.DestinationAddrMode );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_STREAM_BLOCK_BYTES, utAdf_DmaXfer.BlockSize );
    TEST_ASSERT_EQUAL_UINT32( (uint32_t)(uintptr_t)&ADF1_Filter0->DFLTDR, utAdf_DmaXfer.SourceAddr );
    TEST_ASSERT_EQUAL_UINT32( (uint32_t)(uintptr_t)utAdf_StreamBuffer, utAdf_DmaXfer.DestinationAddr );
    TEST_ASSERT_NOT_NULL( (void *)utAdf_DmaConfig.TransferCompleteIsr );
    TEST_ASSERT_NOT_NULL( (void *)utAdf_DmaConfig.HalfTransferIsr );
    TEST_ASSERT_NOT_NULL( (void *)utAdf_DmaConfig.ErrorIsr );

    TEST_ASSERT_BITS( MDF_DFLTCR_DMAEN, 0u, ADF1_Filter0->DFLTCR );
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStart() );
    TEST_ASSERT_BITS( MDF_DFLTCR_DMAEN, MDF_DFLTCR_DMAEN, ADF1_Filter0->DFLTCR );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   A stream can be armed while the acquisition runs (the DMA request was enabled by the acquisition start).
 *
 * \par Expected results
 * - DMA mode: the acquisition starts first (DMAEN set although no stream is armed), then the stream is armed:
 *   ADF_REQUEST_OK, the channel is configured and enabled.
 */
void Ut_Adf_Set_StreamStart_DmaModeFilterRunning_ArmsChannel( void )
{
#if defined(ADF1)
    adf_Config_t              config  = UtAdf_Get_Config();
    const adf_StreamRequest_t request = UtAdf_Get_StreamRequest( ADF_BUFFER_ONESHOT );

    config.XferMode = ADF_XFER_MODE_DMA;
    UtAdf_Init_Module( &config );
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStart() );
    TEST_ASSERT_BITS( MDF_DFLTCR_DMAEN, MDF_DFLTCR_DMAEN, ADF1_Filter0->DFLTCR );

    UtAdf_Set_DmaMocks();
    Gpdma_Set_InterruptActive_ExpectAndReturn( GPDMA_PERIPH_1, GPDMA_CHANNEL_0, GPDMA_REQUEST_OK );
    Gpdma_Set_ChannelActive_ExpectAndReturn( GPDMA_PERIPH_1, GPDMA_CHANNEL_0, GPDMA_REQUEST_OK );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStart( &request ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdf_DmaInitCnt );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_StreamStart() returns an error and arms nothing when the Gpdma channel cannot be initialized.
 *
 * \par Expected results
 * - Gpdma_Init() fails: ADF_REQUEST_ERROR, no further Gpdma call, the stream is not armed (Adf_Set_StreamStop()
 *   returns ADF_REQUEST_ERROR).
 */
void Ut_Adf_Set_StreamStart_DmaInitFails_ReturnsErrorAndStaysUnarmed( void )
{
#if defined(ADF1)
    adf_Config_t              config  = UtAdf_Get_Config();
    const adf_StreamRequest_t request = UtAdf_Get_StreamRequest( ADF_BUFFER_ONESHOT );

    config.XferMode = ADF_XFER_MODE_DMA;
    UtAdf_Init_Module( &config );
    UtAdf_Configure_Filter();
    UtAdf_Set_DmaMocks();
    utAdf_GpdmaInitResult = GPDMA_REQUEST_ERROR;

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_StreamStart( &request ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_StreamStop() );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   The Gpdma callbacks of a stream call the callbacks of the application and arm a circular stream again.
 *
 * \par Expected results
 * - Half transfer: the half callback of the application.
 * - Transfer complete of a circular stream: block size, destination and channel are set again, the end of buffer
 *   callback is called.
 * - A failing re-arm is reported as the DMA error and the end of buffer callback is still called.
 * - A Gpdma error: the error callback with ADF_ERROR_DMA, Adf_Get_XferError() returns it.
 */
void Ut_Adf_DmaCallbacks_CircularStream_ReportAndRearm( void )
{
#if defined(ADF1)
    adf_ErrorMask_t errorMask = ADF_ERROR_NONE;

    UtAdf_Start_DmaStream( ADF_BUFFER_CIRCULAR );

    utAdf_DmaConfig.HalfTransferIsr();
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdf_HalfCnt );

    Gpdma_Set_BlockSize_ExpectAndReturn( GPDMA_PERIPH_1, GPDMA_CHANNEL_0, UT_ADF_STREAM_BLOCK_BYTES, GPDMA_REQUEST_OK );
    Gpdma_Set_DestinationAddr_ExpectAndReturn( GPDMA_PERIPH_1,
                                               GPDMA_CHANNEL_0,
                                               (gpdma_DstAddr_t)(uintptr_t)utAdf_StreamBuffer,
                                               GPDMA_REQUEST_OK );
    Gpdma_Set_ChannelActive_ExpectAndReturn( GPDMA_PERIPH_1, GPDMA_CHANNEL_0, GPDMA_REQUEST_OK );
    utAdf_DmaConfig.TransferCompleteIsr();
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdf_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdf_ErrCnt );

    Gpdma_Set_BlockSize_ExpectAndReturn( GPDMA_PERIPH_1,
                                         GPDMA_CHANNEL_0,
                                         UT_ADF_STREAM_BLOCK_BYTES,
                                         GPDMA_REQUEST_ERROR );
    utAdf_DmaConfig.TransferCompleteIsr();
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_TWO_EVENTS, utAdf_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdf_ErrCnt );
    TEST_ASSERT_EQUAL_UINT32( ADF_ERROR_DMA, utAdf_ErrMask );

    utAdf_DmaConfig.ErrorIsr( GPDMA_ERROR_TRANSFER );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_TWO_EVENTS, utAdf_ErrCnt );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_XferError( &errorMask ) );
    TEST_ASSERT_EQUAL_UINT32( ADF_ERROR_DMA, errorMask );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   A one shot DMA stream ends at the transfer complete and its channel is released by the next start.
 *
 * \par Expected results
 * - Transfer complete: no re-arm call, the end of buffer callback is called, the FIFO overrun interrupt is disabled.
 * - The next Adf_Set_StreamStart() releases the channel (Gpdma_Deinit()) and configures it again.
 * - Adf_Set_StreamStop() of the armed stream disables the channel interrupt and releases the channel.
 */
void Ut_Adf_DmaCallbacks_OneShotStream_EndsAndChannelIsReleased( void )
{
#if defined(ADF1)
    const adf_StreamRequest_t request = UtAdf_Get_StreamRequest( ADF_BUFFER_ONESHOT );

    UtAdf_Start_DmaStream( ADF_BUFFER_ONESHOT );
    utAdf_DmaConfig.TransferCompleteIsr();
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdf_CompleteCnt );
    TEST_ASSERT_BITS( MDF_DFLTIER_DOVRIE, 0u, ADF1_Filter0->DFLTIER );

    Gpdma_Deinit_ExpectAndReturn( GPDMA_PERIPH_1, GPDMA_CHANNEL_0, GPDMA_REQUEST_OK );
    Gpdma_Set_InterruptActive_ExpectAndReturn( GPDMA_PERIPH_1, GPDMA_CHANNEL_0, GPDMA_REQUEST_OK );
    Gpdma_Set_ChannelActive_ExpectAndReturn( GPDMA_PERIPH_1, GPDMA_CHANNEL_0, GPDMA_REQUEST_OK );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStart( &request ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_TWO_EVENTS, utAdf_DmaInitCnt );

    Gpdma_Set_InterruptInactive_ExpectAndReturn( GPDMA_PERIPH_1, GPDMA_CHANNEL_0, GPDMA_REQUEST_OK );
    Gpdma_Deinit_ExpectAndReturn( GPDMA_PERIPH_1, GPDMA_CHANNEL_0, GPDMA_REQUEST_OK );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStop() );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Deinit() releases the Gpdma channel of an armed DMA stream.
 *
 * \par Expected results
 * - The channel interrupt is disabled and the channel is released, the module is deinitialized.
 */
void Ut_Adf_Deinit_DmaStreamArmed_ReleasesChannel( void )
{
#if defined(ADF1)
    UtAdf_Start_DmaStream( ADF_BUFFER_ONESHOT );

    Gpdma_Set_InterruptInactive_ExpectAndReturn( GPDMA_PERIPH_1, GPDMA_CHANNEL_0, GPDMA_REQUEST_OK );
    Gpdma_Deinit_ExpectAndReturn( GPDMA_PERIPH_1, GPDMA_CHANNEL_0, GPDMA_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Deinit() );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   The interrupt of the filter reports the errors, clears their flags and Adf_Get_XferError() returns them.
 *
 * \par Expected results
 * - FIFO overrun, reshape filter overrun and saturation flags: the error callback is called once with the three
 *   errors, only these flags are written to the status register (to clear them).
 * - Adf_Get_XferError() returns the errors; the next stream start clears them.
 * - A null pointer and a call before Adf_Init() return ADF_REQUEST_ERROR.
 */
void Ut_Adf_Isr_Errors_ReportAndClearFlags( void )
{
#if defined(ADF1)
    const adf_StreamRequest_t request   = UtAdf_Get_StreamRequest( ADF_BUFFER_ONESHOT );
    adf_ErrorMask_t           errorMask = ADF_ERROR_NONE;

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_XferError( &errorMask ) );
    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStart( &request ) );

    ADF1_Filter0->DFLTISR = ( MDF_DFLTISR_DOVRF | MDF_DFLTISR_RFOVRF | MDF_DFLTISR_SATF );
    TEST_ASSERT_NOT_NULL( (void *)utAdf_IsrHandler );
    utAdf_IsrHandler();

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdf_ErrCnt );
    TEST_ASSERT_EQUAL_UINT32( ( ADF_ERROR_FIFO_OVERRUN | ADF_ERROR_RESHAPE_OVERRUN | ADF_ERROR_SATURATION ),
                              utAdf_ErrMask );
    TEST_ASSERT_EQUAL_UINT32( ( MDF_DFLTISR_DOVRF | MDF_DFLTISR_RFOVRF | MDF_DFLTISR_SATF ), ADF1_Filter0->DFLTISR );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_XferError( &errorMask ) );
    TEST_ASSERT_EQUAL_UINT32( utAdf_ErrMask, errorMask );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStop() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStart( &request ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_XferError( &errorMask ) );
    TEST_ASSERT_EQUAL_UINT32( ADF_ERROR_NONE, errorMask );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_XferError( ADF_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   The interrupt of the filter reports the clock absence of an SPI interface.
 *
 * \par Expected results
 * - The clock absence flag: the error callback is called once with ADF_ERROR_CLOCK_ABSENCE, only this flag is written
 *   to the status register.
 * - An interrupt without a flag calls nothing and writes nothing.
 */
void Ut_Adf_Isr_ClockAbsence_ReportsErrorAndClearsFlag( void )
{
#if defined(ADF1)
    adf_Config_t config = UtAdf_Get_Config();

    config.Sitf.Mode = ADF_SITF_SPI;
    UtAdf_Init_Module( &config );

    ADF1_Filter0->DFLTISR = 0u;
    utAdf_IsrHandler();
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdf_ErrCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, ADF1_Filter0->DFLTISR );

    ADF1_Filter0->DFLTISR = MDF_DFLTISR_CKABF;
    utAdf_IsrHandler();
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdf_ErrCnt );
    TEST_ASSERT_EQUAL_UINT32( ADF_ERROR_CLOCK_ABSENCE, utAdf_ErrMask );
    TEST_ASSERT_EQUAL_HEX32( MDF_DFLTISR_CKABF, ADF1_Filter0->DFLTISR );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}

/* ========================== SOUND ACTIVITY DETECTOR ======================== */

/**
 * \brief   Adf_Set_SadConfig() programs the configuration of the detector.
 *
 * \par Expected results
 * - The sound mode with a frame of 64 samples, no hysteresis, the threshold 24.1 dB, the highest minimum noise level,
 *   4 learning frames, the highest noise slope, the hangover of 512 frames, the event on exit and the capture all the
 *   time: SADMOD 1, FRSIZE 3, DETCFG, DATCAP 3, SNTHR 7, ANSLP 7, LFRNB 1, HGOVR 7, ANMIN 8191.
 * - The noise mode with the capture on a sound: SADMOD 2, DATCAP 1.
 */
void Ut_Adf_Set_SadConfig_ValidConfig_ProgramsRegisters( void )
{
#if defined(ADF1)
    adf_SadConfig_t sadConfig;

    UtAdf_Init_Pdm();
    sadConfig.Mode        = ADF_SAD_MODE_SOUND;
    sadConfig.FrameSize   = ADF_SAD_FRAME_64;
    sadConfig.Hysteresis  = ADF_FUNCTION_INACTIVE;
    sadConfig.Threshold   = ADF_SAD_THRESHOLD_24_1_DB;
    sadConfig.NoiseMin    = UT_ADF_SAD_NOISE_MIN;
    sadConfig.LearnFrames = ADF_SAD_LEARN_4;
    sadConfig.NoiseSlope  = ADF_SAD_SLOPE_MAX;
    sadConfig.Hangover    = ADF_SAD_HANGOVER_512;
    sadConfig.EventOnExit = ADF_FUNCTION_ACTIVE;
    sadConfig.Capture     = ADF_SAD_CAPTURE_ALWAYS;
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadConfig( &sadConfig ) );

    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SADMOD_SOUND,
                              UtAdf_Field( ADF1_Filter0->SADCR, MDF_SADCR_SADMOD_Msk, MDF_SADCR_SADMOD_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_FRSIZE_64,
                              UtAdf_Field( ADF1_Filter0->SADCR, MDF_SADCR_FRSIZE_Msk, MDF_SADCR_FRSIZE_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_DATCAP_ALWAYS,
                              UtAdf_Field( ADF1_Filter0->SADCR, MDF_SADCR_DATCAP_Msk, MDF_SADCR_DATCAP_Pos ) );
    TEST_ASSERT_BITS( ( MDF_SADCR_HYSTEN | MDF_SADCR_DETCFG | MDF_SADCR_SADEN ),
                      MDF_SADCR_DETCFG,
                      ADF1_Filter0->SADCR );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SNTHR_24_1_DB,
                              UtAdf_Field( ADF1_Filter0->SADCFGR, MDF_SADCFGR_SNTHR_Msk, MDF_SADCFGR_SNTHR_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( ADF_SAD_SLOPE_MAX,
                              UtAdf_Field( ADF1_Filter0->SADCFGR, MDF_SADCFGR_ANSLP_Msk, MDF_SADCFGR_ANSLP_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_LFRNB_4,
                              UtAdf_Field( ADF1_Filter0->SADCFGR, MDF_SADCFGR_LFRNB_Msk, MDF_SADCFGR_LFRNB_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_HGOVR_512,
                              UtAdf_Field( ADF1_Filter0->SADCFGR, MDF_SADCFGR_HGOVR_Msk, MDF_SADCFGR_HGOVR_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SAD_NOISE_MIN,
                              UtAdf_Field( ADF1_Filter0->SADCFGR, MDF_SADCFGR_ANMIN_Msk, MDF_SADCFGR_ANMIN_Pos ) );

    sadConfig.Mode    = ADF_SAD_MODE_NOISE;
    sadConfig.Capture = ADF_SAD_CAPTURE_ON_SOUND;
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadConfig( &sadConfig ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SADMOD_NOISE,
                              UtAdf_Field( ADF1_Filter0->SADCR, MDF_SADCR_SADMOD_Msk, MDF_SADCR_SADMOD_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_DATCAP_ON_SOUND,
                              UtAdf_Field( ADF1_Filter0->SADCR, MDF_SADCR_DATCAP_Msk, MDF_SADCR_DATCAP_Pos ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_SadConfig() rejects an invalid configuration before a register is written.
 *
 * \par Expected results
 * - A null pointer, a call before Adf_Init() and every field out of its list or its range (mode, frame size,
 *   hysteresis state, threshold, minimum noise level, learning frames, noise slope, hangover, event state, capture):
 *   ADF_REQUEST_ERROR.
 * - The hysteresis in the noise mode: ADF_REQUEST_ERROR.
 * - The detector registers keep their pattern.
 */
void Ut_Adf_Set_SadConfig_InvalidConfig_ReturnsErrorWithoutWrite( void )
{
#if defined(ADF1)
    adf_Config_t    config = UtAdf_Get_Config();
    adf_SadConfig_t sadConfig = config.Sad;

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );
    UtAdf_Init_Pdm();
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( ADF_NULL_PTR ) );
    ADF1_Filter0->SADCR   = UT_ADF_SADCR_PATTERN;
    ADF1_Filter0->SADCFGR = UT_ADF_REG_PATTERN;

    sadConfig = config.Sad;
    sadConfig.Mode = ADF_SAD_MODE_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );

    sadConfig = config.Sad;
    sadConfig.FrameSize = ADF_SAD_FRAME_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );

    sadConfig = config.Sad;
    sadConfig.Hysteresis = (adf_FunctionState_t)( ADF_FUNCTION_ACTIVE + 1u );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );

    sadConfig = config.Sad;
    sadConfig.Threshold = ADF_SAD_THRESHOLD_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );

    sadConfig = config.Sad;
    sadConfig.NoiseMin = ADF_SAD_NOISE_MIN_MAX + 1u;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );

    sadConfig = config.Sad;
    sadConfig.LearnFrames = ADF_SAD_LEARN_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );

    sadConfig = config.Sad;
    sadConfig.NoiseSlope = ADF_SAD_SLOPE_MAX + 1u;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );

    sadConfig = config.Sad;
    sadConfig.Hangover = ADF_SAD_HANGOVER_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );

    sadConfig = config.Sad;
    sadConfig.EventOnExit = (adf_FunctionState_t)( ADF_FUNCTION_ACTIVE + 1u );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );

    sadConfig = config.Sad;
    sadConfig.Capture = ADF_SAD_CAPTURE_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );

    sadConfig = config.Sad;
    sadConfig.Mode       = ADF_SAD_MODE_NOISE;
    sadConfig.Hysteresis = ADF_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );

    TEST_ASSERT_EQUAL_HEX32( UT_ADF_SADCR_PATTERN, ADF1_Filter0->SADCR );
    TEST_ASSERT_EQUAL_HEX32( UT_ADF_REG_PATTERN, ADF1_Filter0->SADCFGR );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_SadConfig() rejects an enabled detector and a configuration that the registers do not keep.
 *
 * \par Expected results
 * - After Adf_Set_SadActive(): ADF_REQUEST_ERROR (the registers are protected), the registers are not changed.
 * - A hardware model that does not keep the configuration register: ADF_REQUEST_ERROR, the detector writes its
 *   configuration again at the next Adf_Set_SadActive().
 */
void Ut_Adf_Set_SadConfig_ActiveDetectorOrReadBackDiffers_ReturnsError( void )
{
#if defined(ADF1)
    adf_SadConfig_t sadConfig = UtAdf_Get_Config().Sad;

    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadActive() );

    sadConfig.FrameSize = ADF_SAD_FRAME_64;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_FRSIZE_512,
                              UtAdf_Field( ADF1_Filter0->SADCR, MDF_SADCR_FRSIZE_Msk, MDF_SADCR_FRSIZE_Pos ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadInactive() );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtAdf_HwModelSadCfgNotKept ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_SadActive() programs the configuration of the module, enables the detector and starts the filter.
 *
 * \par Expected results
 * - Without Adf_Set_SadConfig() the configuration of Adf_Init() is written: SADMOD 0, FRSIZE 6, HYSTEN, DATCAP 0,
 *   SNTHR 3, LFRNB 4, HGOVR 1, ANMIN 100.
 * - The detector is enabled and active, the sound detection interrupt is enabled, the filter is enabled and active
 *   (the detector works on the samples of the filter).
 * - Adf_Get_SadState() is learning when the hardware says so.
 */
void Ut_Adf_Set_SadActive_ConfiguredFilter_EnablesDetectorAndStartsFilter( void )
{
#if defined(ADF1)
    adf_SadState_t sadState = ADF_SAD_STATE_CNT;

    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadActive() );

    TEST_ASSERT_BITS( ( MDF_SADCR_SADEN | MDF_SADCR_SADACTIVE ),
                      ( MDF_SADCR_SADEN | MDF_SADCR_SADACTIVE ),
                      ADF1_Filter0->SADCR );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_FRSIZE_512,
                              UtAdf_Field( ADF1_Filter0->SADCR, MDF_SADCR_FRSIZE_Msk, MDF_SADCR_FRSIZE_Pos ) );
    TEST_ASSERT_BITS( ( MDF_SADCR_SADMOD_Msk | MDF_SADCR_HYSTEN | MDF_SADCR_DETCFG | MDF_SADCR_DATCAP_Msk ),
                      MDF_SADCR_HYSTEN,
                      ADF1_Filter0->SADCR );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SNTHR_12_DB,
                              UtAdf_Field( ADF1_Filter0->SADCFGR, MDF_SADCFGR_SNTHR_Msk, MDF_SADCFGR_SNTHR_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_LFRNB_32,
                              UtAdf_Field( ADF1_Filter0->SADCFGR, MDF_SADCFGR_LFRNB_Msk, MDF_SADCFGR_LFRNB_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_HGOVR_8,
                              UtAdf_Field( ADF1_Filter0->SADCFGR, MDF_SADCFGR_HGOVR_Msk, MDF_SADCFGR_HGOVR_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( ADF_SAD_NOISE_MIN_DEFAULT,
                              UtAdf_Field( ADF1_Filter0->SADCFGR, MDF_SADCFGR_ANMIN_Msk, MDF_SADCFGR_ANMIN_Pos ) );
    TEST_ASSERT_BITS( MDF_DFLTIER_SDDETIE, MDF_DFLTIER_SDDETIE, ADF1_Filter0->DFLTIER );
    TEST_ASSERT_BITS( ( MDF_DFLTCR_DFLTEN | MDF_DFLTCR_DFLTACTIVE ),
                      ( MDF_DFLTCR_DFLTEN | MDF_DFLTCR_DFLTACTIVE ),
                      ADF1_Filter0->DFLTCR );

    UtAdf_Set_SadState( UT_ADF_SADST_LEARN );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_SadState( &sadState ) );
    TEST_ASSERT_EQUAL( ADF_SAD_LEARNING, sadState );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_SadActive() keeps a running filter and a detector that is enabled already.
 *
 * \par Expected results
 * - The filter runs already: the detector is enabled, the control register of the filter is not programmed again
 *   (the discard count of the running filter stays).
 * - A second Adf_Set_SadActive() returns ADF_REQUEST_OK without a change.
 * - The configuration of Adf_Set_SadConfig() is the one in the registers.
 */
void Ut_Adf_Set_SadActive_FilterRunningAndSecondCall_KeepsFilterAndConfig( void )
{
#if defined(ADF1)
    adf_SadConfig_t sadConfig = UtAdf_Get_Config().Sad;

    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStart() );
    ADF1_Filter0->DFLTCR |= ( UT_ADF_DISCARD_CNT << MDF_DFLTCR_NBDIS_Pos );

    sadConfig.FrameSize = ADF_SAD_FRAME_64;
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadConfig( &sadConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadActive() );
    TEST_ASSERT_BITS( MDF_SADCR_SADACTIVE, MDF_SADCR_SADACTIVE, ADF1_Filter0->SADCR );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_FRSIZE_64,
                              UtAdf_Field( ADF1_Filter0->SADCR, MDF_SADCR_FRSIZE_Msk, MDF_SADCR_FRSIZE_Pos ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_DISCARD_CNT,
                              UtAdf_Field( ADF1_Filter0->DFLTCR, MDF_DFLTCR_NBDIS_Msk, MDF_DFLTCR_NBDIS_Pos ) );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadActive() );
    TEST_ASSERT_BITS( MDF_SADCR_SADACTIVE, MDF_SADCR_SADACTIVE, ADF1_Filter0->SADCR );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_SadActive() disables the detector when the filter cannot be started or the detector does not start.
 *
 * \par Expected results
 * - A detector that never becomes active (no hardware model): ADF_REQUEST_ERROR, the interrupts stay disabled.
 * - A configuration that the registers do not keep: ADF_REQUEST_ERROR, the detector is disabled.
 */
void Ut_Adf_Set_SadActive_HardwareProblem_ReturnsErrorAndDisablesDetector( void )
{
#if defined(ADF1)
    const adf_SadConfig_t sadConfig = UtAdf_Get_Config().Sad;

    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelInactive() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadActive() );
    TEST_ASSERT_BITS( MDF_SADCR_SADEN, 0u, ADF1_Filter0->SADCR );
    TEST_ASSERT_BITS( MDF_DFLTIER_SDDETIE, 0u, ADF1_Filter0->DFLTIER );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtAdf_HwModelSadCfgNotKept ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadActive() );
    TEST_ASSERT_BITS( MDF_SADCR_SADEN, 0u, ADF1_Filter0->SADCR );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Set_SadInactive() disables the detector and keeps the filter running.
 *
 * \par Expected results
 * - The detector enable and active bits are cleared, the sound detection interrupt is disabled, the filter keeps
 *   running, Adf_Get_SadState() is idle.
 * - A second call and a call of a detector that was never enabled return ADF_REQUEST_OK, a call before Adf_Init()
 *   returns ADF_REQUEST_ERROR, a detector that does not stop returns ADF_REQUEST_ERROR.
 */
void Ut_Adf_Set_SadInactive_ActiveDetector_DisablesDetector( void )
{
#if defined(ADF1)
    adf_SadState_t sadState = ADF_SAD_STATE_CNT;

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadInactive() );
    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadInactive() );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadActive() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadInactive() );
    TEST_ASSERT_BITS( ( MDF_SADCR_SADEN | MDF_SADCR_SADACTIVE ), 0u, ADF1_Filter0->SADCR );
    TEST_ASSERT_BITS( MDF_DFLTIER_SDDETIE, 0u, ADF1_Filter0->DFLTIER );
    TEST_ASSERT_BITS( MDF_DFLTCR_DFLTACTIVE, MDF_DFLTCR_DFLTACTIVE, ADF1_Filter0->DFLTCR );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_SadState( &sadState ) );
    TEST_ASSERT_EQUAL( ADF_SAD_IDLE, sadState );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadInactive() );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadActive() );
    ADF1_Filter0->SADCR |= MDF_SADCR_SADACTIVE;
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelInactive() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadInactive() );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Get_SadState() maps the state field of the detector.
 *
 * \par Expected results
 * - A detector that is not enabled: idle (also before the first enable).
 * - Enabled: the field 0 is learning, 1 is monitoring, 3 is sound detected, the reserved value 2 returns
 *   ADF_REQUEST_ERROR.
 * - A null pointer and a call before Adf_Init() return ADF_REQUEST_ERROR.
 */
void Ut_Adf_Get_SadState_StateField_ReturnsState( void )
{
#if defined(ADF1)
    adf_SadState_t sadState = ADF_SAD_STATE_CNT;

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_SadState( &sadState ) );
    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_SadState( ADF_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_SadState( &sadState ) );
    TEST_ASSERT_EQUAL( ADF_SAD_IDLE, sadState );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadActive() );
    UtAdf_Set_SadState( UT_ADF_SADST_MONITOR );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_SadState( &sadState ) );
    TEST_ASSERT_EQUAL( ADF_SAD_MONITORING, sadState );

    UtAdf_Set_SadState( UT_ADF_SADST_DETECT );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_SadState( &sadState ) );
    TEST_ASSERT_EQUAL( ADF_SAD_SOUND_DETECTED, sadState );

    UtAdf_Set_SadState( UT_ADF_SADST_RESERVED );
    sadState = ADF_SAD_STATE_CNT;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_SadState( &sadState ) );
    TEST_ASSERT_EQUAL( ADF_SAD_STATE_CNT, sadState );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   Adf_Get_NoiseLevel() returns the ambient noise level and clears the flag that refreshes it.
 *
 * \par Expected results
 * - An enabled detector: the 15 bit level of the register is returned, the sound level flag is written to the status
 *   register (to clear it).
 * - A detector that is not enabled: ADF_REQUEST_OK with 0 (no level), no flag is written.
 * - A null pointer and a call before Adf_Init() return ADF_REQUEST_ERROR.
 */
void Ut_Adf_Get_NoiseLevel_Detector_ReturnsLevelAndClearsFlag( void )
{
#if defined(ADF1)
    adf_Level_t noiseLevel = UT_ADF_SENTINEL_16;

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_NoiseLevel( &noiseLevel ) );
    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_NoiseLevel( ADF_NULL_PTR ) );

    ADF1_Filter0->SADANLVR = UT_ADF_SAD_NOISE_LEVEL;
    ADF1_Filter0->DFLTISR  = 0u;
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_NoiseLevel( &noiseLevel ) );
    TEST_ASSERT_EQUAL_UINT16( 0u, noiseLevel );
    TEST_ASSERT_EQUAL_HEX32( 0u, ADF1_Filter0->DFLTISR );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadActive() );
    ADF1_Filter0->SADANLVR = ( UT_ADF_SAD_NOISE_LEVEL | UT_ADF_SAD_LEVEL_UPPER_BITS );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_NoiseLevel( &noiseLevel ) );
    TEST_ASSERT_EQUAL_UINT16( UT_ADF_SAD_NOISE_LEVEL, noiseLevel );
    TEST_ASSERT_EQUAL_HEX32( MDF_DFLTISR_SDLVLF, ADF1_Filter0->DFLTISR );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   The interrupt of the filter reports the sound detection event with the state of the detector.
 *
 * \par Expected results
 * - The detection flag with the detector in the sound state: the callback gets ADF_SAD_SOUND_DETECTED, only the
 *   detection flag is written to the status register.
 * - The event of the end of a sound (the detector is monitoring again): the callback gets ADF_SAD_MONITORING.
 * - The reserved state: no callback.
 * - A detector callback that is not set: no call (nothing to check but no fault).
 */
void Ut_Adf_Isr_SoundDetection_CallsSadCallbackWithState( void )
{
#if defined(ADF1)
    UtAdf_Init_Pdm();
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadActive() );

    UtAdf_Set_SadState( UT_ADF_SADST_DETECT );
    ADF1_Filter0->DFLTISR = MDF_DFLTISR_SDDETF;
    utAdf_IsrHandler();
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdf_SadCnt );
    TEST_ASSERT_EQUAL( ADF_SAD_SOUND_DETECTED, utAdf_SadState );
    TEST_ASSERT_EQUAL_HEX32( MDF_DFLTISR_SDDETF, ADF1_Filter0->DFLTISR );

    UtAdf_Set_SadState( UT_ADF_SADST_MONITOR );
    ADF1_Filter0->DFLTISR = MDF_DFLTISR_SDDETF;
    utAdf_IsrHandler();
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_TWO_EVENTS, utAdf_SadCnt );
    TEST_ASSERT_EQUAL( ADF_SAD_MONITORING, utAdf_SadState );

    UtAdf_Set_SadState( UT_ADF_SADST_RESERVED );
    ADF1_Filter0->DFLTISR = MDF_DFLTISR_SDDETF;
    utAdf_IsrHandler();
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_TWO_EVENTS, utAdf_SadCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdf_ErrCnt );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}


/**
 * \brief   The sound detection event without a callback of the application does nothing.
 *
 * \par Expected results
 * - The detection flag is cleared and no callback is called (there is none), no error is reported.
 */
void Ut_Adf_Isr_SoundDetectionWithoutCallback_ClearsFlag( void )
{
#if defined(ADF1)
    adf_Config_t config = UtAdf_Get_Config();

    config.SadCallback = ADF_NULL_PTR;
    UtAdf_Init_Module( &config );
    UtAdf_Configure_Filter();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadActive() );

    UtAdf_Set_SadState( UT_ADF_SADST_DETECT );
    ADF1_Filter0->DFLTISR = MDF_DFLTISR_SDDETF;
    utAdf_IsrHandler();
    TEST_ASSERT_EQUAL_HEX32( MDF_DFLTISR_SDDETF, ADF1_Filter0->DFLTISR );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdf_SadCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdf_ErrCnt );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}

/* ============================== INTERRUPTS ================================= */

/**
 * \brief   Adf_Set_IrqPriority() sets the priority of the filter interrupt, Adf_Get_IrqPriority() returns it.
 *
 * \par Expected results
 * - Before Adf_Init() and for a null pointer: ADF_REQUEST_ERROR.
 * - After Adf_Init() the priority of the configuration is returned, after Adf_Set_IrqPriority() the new one; the Nvic
 *   module got it for the filter line.
 * - A priority that the Nvic module rejects: ADF_REQUEST_ERROR, the priority stays.
 */
void Ut_Adf_IrqPriority_SetAndGet_UsesFilterLine( void )
{
#if defined(ADF1)
    adf_IrqPrio_t irqPriority = 0u;

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_IrqPriority( UT_ADF_IRQ_PRIO ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_IrqPriority( &irqPriority ) );

    UtAdf_Init_Pdm();
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_IrqPriority( &irqPriority ) );
    TEST_ASSERT_EQUAL_UINT32( ADF_IRQ_PRIORITY_DEFAULT, irqPriority );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_IrqPriority( UT_ADF_IRQ_PRIO ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_IrqPriority( &irqPriority ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_IRQ_PRIO, irqPriority );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_IRQ_PRIO, utAdf_IrqPrio );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_IrqPriority( ADF_NULL_PTR ) );


    utAdf_NvicPrioResult = NVIC_REQUEST_ERROR;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_IrqPriority( UT_ADF_IRQ_PRIO + 1u ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_IrqPriority( &irqPriority ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_IRQ_PRIO, irqPriority );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}

/* ================================== PINS =================================== */

/**
 * \brief   Adf_InitSdGpio() and Adf_InitClockGpio() configure the pin of the item as the alternate function.
 *
 * \par Expected results
 * - ADF_SD_PIN_0_PE4: port E, pin 4, AF3, alternate mode, no pull; a common clock pin through Adf_InitClockGpio().
 * - The unused items and the items of another signal are rejected without a Gpio call.
 * - A pin that the Gpio module rejects: ADF_REQUEST_ERROR.
 */
void Ut_Adf_InitGpio_PinItems_ConfiguresPinOrReturnsError( void )
{
#if defined(ADF1)
    UtAdf_Set_Mocks();

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_InitSdGpio( ADF_SD_PIN_0_PE4 ) );
    TEST_ASSERT_EQUAL( GPIO_PORT_E, utAdf_GpioConfig.PortId );
    TEST_ASSERT_EQUAL( GPIO_PIN_ID_4, utAdf_GpioConfig.PinId );
    TEST_ASSERT_EQUAL( GPIO_ALT_FUNC_3, utAdf_GpioConfig.PinAltFunction );
    TEST_ASSERT_EQUAL( GPIO_PIN_MODE_ALTERNATE, utAdf_GpioConfig.PinMode );
    TEST_ASSERT_EQUAL( GPIO_PIN_PULL_NONE, utAdf_GpioConfig.PinPull );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_InitClockGpio( ADF_CCK_PIN_0_PE2 ) );
    TEST_ASSERT_EQUAL( GPIO_PIN_ID_2, utAdf_GpioConfig.PinId );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_PIN_CNT, utAdf_GpioInitCnt );

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_InitSdGpio( ADF_SD_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_InitSdGpio( (adf_SdPin_t)ADF_CCK_PIN_0_PE2 ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_InitClockGpio( ADF_CLOCK_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_InitClockGpio( (adf_ClockPin_t)ADF_SD_PIN_0_PE4 ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_PIN_CNT, utAdf_GpioInitCnt );

    utAdf_GpioResult = GPIO_REQUEST_ERROR;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_InitSdGpio( ADF_SD_PIN_0_PE4 ) );
#else
    TEST_IGNORE_MESSAGE( "No ADF peripheral on this line." );
#endif /* ADF1 */
}

/* ========================= LINES WITHOUT THE ADF =========================== */

/**
 * \brief   On a line without the ADF peripheral every function returns an error.
 *
 * \par Expected results
 * - Every function that returns a request state returns ADF_REQUEST_ERROR and leaves its outputs untouched.
 * - Adf_Task() returns without an effect, Adf_Get_ModuleVersion() is tested on its own.
 * - On the lines with the ADF peripheral the test is ignored with a message.
 */
void Ut_Adf_EveryFunction_NoPeripheral_ReturnsError( void )
{
#if defined(ADF1)
    TEST_IGNORE_MESSAGE( "The line has the ADF peripheral, see the other tests." );
#else
    adf_Config_t        config       = { ADF_KERNEL_CLK_CNT };
    adf_FilterConfig_t  filterConfig = { ADF_INPUT_CNT };
    adf_SadConfig_t     sadConfig    = { ADF_SAD_MODE_CNT };
    adf_StreamRequest_t request      = { ADF_NULL_PTR, 0u, ADF_BUFFER_ONESHOT };
    adf_SitfConfig_t    sitfConfig   = { ADF_SITF_MODE_CNT };
    adf_ClockConfig_t   clockConfig  = { 0u };
    adf_Frequency_Hz_t  frequency    = UT_ADF_SENTINEL;
    adf_Sample_t        sample       = UT_ADF_SENTINEL;
    adf_FilterState_t   filterState  = ADF_FILTER_STATE_CNT;
    adf_SadState_t      sadState     = ADF_SAD_STATE_CNT;
    adf_Level_t         noiseLevel   = UT_ADF_SENTINEL_16;
    adf_ErrorMask_t     errorMask    = ADF_ERROR_NONE;
    adf_IrqPrio_t       irqPriority  = UT_ADF_IRQ_PRIO;

    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Deinit() );
    Adf_Task();
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SitfConfig( &sitfConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_ClockConfig( &clockConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &filterConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_OutputRate( &frequency ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_Gain( 0 ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_AcquisitionStart() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_AcquisitionStop() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_Sample( &sample ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_FilterState( &filterState ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_StreamStart( &request ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_StreamStop() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_XferError( &errorMask ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadActive() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadInactive() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_SadState( &sadState ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_NoiseLevel( &noiseLevel ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_IrqPriority( UT_ADF_IRQ_PRIO ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_IrqPriority( &irqPriority ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_InitSdGpio( ADF_SD_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_InitClockGpio( ADF_CLOCK_PIN_UNUSED ) );

    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SENTINEL, frequency );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_SENTINEL, (uint32_t)sample );
    TEST_ASSERT_EQUAL( ADF_FILTER_STATE_CNT, filterState );
    TEST_ASSERT_EQUAL( ADF_SAD_STATE_CNT, sadState );
    TEST_ASSERT_EQUAL_UINT16( UT_ADF_SENTINEL_16, noiseLevel );
    TEST_ASSERT_EQUAL_UINT32( UT_ADF_IRQ_PRIO, irqPriority );
#endif /* ADF1 */
}

/* ========================== LOCAL FUNCTIONS =============================== */

#if defined(ADF1)

/** Returns the field of a register value */
static uint32_t UtAdf_Field( uint32_t regValue, uint32_t mask, uint32_t pos )
{
    return ( ( regValue & mask ) >> pos );
}


/** Follows an enable bit with its active flag: the flag is set while the enable bit is set */
static void UtAdf_Mirror( volatile uint32_t * const reg, uint32_t enableMask, uint32_t activeMask )
{
    if( 0u != ( *reg & enableMask ) )
    {
        (void)__atomic_or_fetch( reg, activeMask, __ATOMIC_SEQ_CST );
    }
    else
    {
        (void)__atomic_and_fetch( reg, ~activeMask, __ATOMIC_SEQ_CST );
    }
}


/** HW model: the active flags follow the enable bits of the clock generator, the serial interface, the filter and the
 *  sound activity detector; the bitstream matrix is active while the filter is enabled */
static void UtAdf_HwModel( void )
{
    UtAdf_Mirror( &ADF1->CKGCR, MDF_CKGCR_CKGDEN, MDF_CKGCR_CKGACTIVE );
    UtAdf_Mirror( &ADF1_Filter0->SITFCR, MDF_SITFCR_SITFEN, MDF_SITFCR_SITFACTIVE );
    UtAdf_Mirror( &ADF1_Filter0->DFLTCR, MDF_DFLTCR_DFLTEN, MDF_DFLTCR_DFLTACTIVE );
    UtAdf_Mirror( &ADF1_Filter0->SADCR, MDF_SADCR_SADEN, MDF_SADCR_SADACTIVE );

    if( 0u != ( ADF1_Filter0->DFLTCR & MDF_DFLTCR_DFLTEN ) )
    {
        (void)__atomic_or_fetch( &ADF1_Filter0->BSMXCR, MDF_BSMXCR_BSMXACTIVATE, __ATOMIC_SEQ_CST );
    }
    else
    {
        (void)__atomic_and_fetch( &ADF1_Filter0->BSMXCR, ~MDF_BSMXCR_BSMXACTIVATE, __ATOMIC_SEQ_CST );
    }
}


/** HW model as \ref UtAdf_HwModel, the symbol threshold field of the interface keeps zero (the write is ignored) */
static void UtAdf_HwModelSthNotKept( void )
{
    UtAdf_HwModel();
    (void)__atomic_and_fetch( &ADF1_Filter0->SITFCR, ~MDF_SITFCR_STH_Msk, __ATOMIC_SEQ_CST );
}


/** HW model as \ref UtAdf_HwModel, the bitstream matrix stays active */
static void UtAdf_HwModelBsmxStuck( void )
{
    UtAdf_HwModel();
    (void)__atomic_or_fetch( &ADF1_Filter0->BSMXCR, MDF_BSMXCR_BSMXACTIVATE, __ATOMIC_SEQ_CST );
}


/** HW model as \ref UtAdf_HwModel, the gain field keeps zero (the write is ignored) */
static void UtAdf_HwModelScaleNotKept( void )
{
    UtAdf_HwModel();
    (void)__atomic_and_fetch( &ADF1_Filter0->DFLTCICR, ~MDF_DFLTCICR_SCALE_Msk, __ATOMIC_SEQ_CST );
}


/** HW model as \ref UtAdf_HwModel, the configuration register of the detector keeps zero (the write is ignored) */
static void UtAdf_HwModelSadCfgNotKept( void )
{
    UtAdf_HwModel();
    (void)__atomic_and_fetch( &ADF1_Filter0->SADCFGR, 0u, __ATOMIC_SEQ_CST );
}


/** Rcc stub: the kernel clock of the test */
static rcc_RequestState_t UtAdf_RccGetClkStub( rcc_PeriphId_t periphId, rcc_FreqHz_t * const periphClk, int callCnt )
{
    (void)periphId;
    (void)callCnt;

    TEST_ASSERT_NOT_NULL( periphClk );
    *periphClk = utAdf_KernelClk;

    return ( RCC_REQUEST_OK );
}


/** Rcc stub: the bus clock of the test */
static rcc_RequestState_t UtAdf_RccGetBusClkStub( rcc_ClkBusId_t busId, rcc_FreqHz_t * const busClk, int callCnt )
{
    (void)busId;
    (void)callCnt;

    TEST_ASSERT_NOT_NULL( busClk );
    *busClk = utAdf_BusClk;

    return ( RCC_REQUEST_OK );
}


/** Gpio stub: remembers the last configuration */
static gpio_RequestState_t UtAdf_GpioInitStub( gpio_Config_t *gpioConfig, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_NOT_NULL( gpioConfig );
    utAdf_GpioConfig = *gpioConfig;
    utAdf_GpioInitCnt++;

    return ( utAdf_GpioResult );
}


/** Nvic stub: remembers the handler of the filter line */
static nvic_RequestState_t UtAdf_NvicHandlerStub( nvic_PeriphIrqList_t irqId,
                                                  const nvic_IsrCallback_t irqHandler,
                                                  int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_EQUAL( NVIC_PERIPH_IRQ_ADF1_FLT0, irqId );
    utAdf_IsrHandler = irqHandler;

    return ( NVIC_REQUEST_OK );
}


/** Nvic stub: remembers the priority of the filter line */
static nvic_RequestState_t UtAdf_NvicPrioStub( nvic_PeriphIrqList_t irqId, nvic_IrqPrio_t irqPrio, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_EQUAL( NVIC_PERIPH_IRQ_ADF1_FLT0, irqId );
    utAdf_IrqPrio = irqPrio;

    return ( utAdf_NvicPrioResult );
}


/** Gpdma stub: the default configuration is all zero */
static gpdma_RequestState_t UtAdf_GpdmaDefaultStub( gpdma_ConfigStruct_t * const configStruct, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_NOT_NULL( configStruct );
    *configStruct = (gpdma_ConfigStruct_t){ 0 };

    return ( GPDMA_REQUEST_OK );
}


/** Gpdma stub: remembers the configuration (and the transfer configuration it points to) */
static gpdma_RequestState_t UtAdf_GpdmaInitStub( gpdma_ConfigStruct_t * const configStruct, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_NOT_NULL( configStruct );
    TEST_ASSERT_NOT_NULL( configStruct->TransferConfig );
    utAdf_DmaConfig = *configStruct;
    utAdf_DmaXfer   = *configStruct->TransferConfig;
    utAdf_DmaInitCnt++;

    return ( utAdf_GpdmaInitResult );
}


/** Callback of the application: half of the buffer */
static void UtAdf_StreamHalfCallback( void )
{
    utAdf_HalfCnt++;
    utAdf_HalfStored = 0u;

    for( uint32_t idx = 0u; UT_ADF_STREAM_CNT > idx; idx++ )
    {
        if( 0 != utAdf_StreamBuffer[ idx ] )
        {
            utAdf_HalfStored++;
        }
        else
        {
            /* The sample is not stored yet */
        }
    }
}


/** Callback of the application: end of the buffer */
static void UtAdf_StreamCompleteCallback( void )
{
    utAdf_CompleteCnt++;
}


/** Callback of the application: sound activity event */
static void UtAdf_SadCallback( adf_SadState_t sadState )
{
    utAdf_SadCnt++;
    utAdf_SadState = sadState;
}


/** Callback of the application: error */
static void UtAdf_ErrorCallback( adf_ErrorMask_t errorMask )
{
    utAdf_ErrCnt++;
    utAdf_ErrMask = (adf_ErrorMask_t)( utAdf_ErrMask | errorMask );
}


/** Sets the stubs of the mocks that every test with a module needs */
static void UtAdf_Set_Mocks( void )
{
    Rcc_Get_PeriphClk_StubWithCallback( UtAdf_RccGetClkStub );
    Rcc_Get_ClkBusClk_StubWithCallback( UtAdf_RccGetBusClkStub );
    Gpio_Init_StubWithCallback( UtAdf_GpioInitStub );
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtAdf_NvicHandlerStub );
    Nvic_Set_PeriphIrq_Prio_StubWithCallback( UtAdf_NvicPrioStub );
    Nvic_Set_PeriphIrq_Active_IgnoreAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_IgnoreAndReturn( NVIC_REQUEST_OK );
}


/** Returns the configuration with the PDM microphone and the callbacks of the tests */
static adf_Config_t UtAdf_Get_Config( void )
{
    adf_Config_t config;

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_DefaultConfig( &config ) );
    config.StreamHalfCallback     = UtAdf_StreamHalfCallback;
    config.StreamCompleteCallback = UtAdf_StreamCompleteCallback;
    config.SadCallback            = UtAdf_SadCallback;
    config.ErrorCallback          = UtAdf_ErrorCallback;

    return ( config );
}


/** Initializes the module with a configuration: the HW model and the mocks are set, the result is checked */
static void UtAdf_Init_Module( const adf_Config_t * const config )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtAdf_HwModel ) );
    UtAdf_Set_Mocks();
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADF1_PLL1Q, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Init( config ) );
}


/** Initializes the module with the PDM microphone configuration */
static void UtAdf_Init_Pdm( void )
{
    const adf_Config_t config = UtAdf_Get_Config();

    UtAdf_Init_Module( &config );
}


/** Returns the audio filter configuration: 16 kHz, Sinc5, reshape filter, high-pass, automatic gain */
static adf_FilterConfig_t UtAdf_Get_FilterConfig( void )
{
    adf_FilterConfig_t config;

    config.Input         = ADF_INPUT_SITF_RISING;
    config.OutputRate    = UT_ADF_OUTPUT_RATE_HZ;
    config.RateTolerance = UT_ADF_TOLERANCE;
    config.CicOrder      = ADF_CIC_SINC5;
    config.Reshape       = ADF_FUNCTION_ACTIVE;
    config.HighPass      = ADF_HIGHPASS_0_00125;
    config.Gain          = ADF_GAIN_AUTO;
    config.Resolution    = ADF_RESOLUTION_24;
    config.DiscardCnt    = 0u;
    config.AcqMode       = ADF_ACQ_CONTINUOUS;
    config.TriggerSrc    = ADF_TRIGGER_NONE;
    config.TriggerEdge   = ADF_TRIGGER_EDGE_RISING;

    return ( config );
}


/** Configures the filter with the audio configuration */
static void UtAdf_Configure_Filter( void )
{
    const adf_FilterConfig_t config = UtAdf_Get_FilterConfig();

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &config ) );
}


/** Makes the filter running: the filter is enabled (the HW model sets the active flag) and the run flag is set */
static void UtAdf_Set_FilterRunning( void )
{
    ADF1_Filter0->DFLTCR = ( MDF_DFLTCR_DFLTEN | MDF_DFLTCR_DFLTRUN );
}


/** Sets the state field of the detector (the HW model does not emulate the detector) */
static void UtAdf_Set_SadState( uint32_t sadState )
{
    ADF1_Filter0->SADCR = ( ( ADF1_Filter0->SADCR & ~MDF_SADCR_SADST_Msk ) | ( sadState << MDF_SADCR_SADST_Pos ) );
}


/** Returns a stream request of the buffer of the tests */
static adf_StreamRequest_t UtAdf_Get_StreamRequest( adf_BufferMode_t bufferMode )
{
    adf_StreamRequest_t request;

    request.Buffer     = utAdf_StreamBuffer;
    request.SampleCnt  = UT_ADF_STREAM_CNT;
    request.BufferMode = bufferMode;

    return ( request );
}


/** Sets the Gpdma stubs: the default configuration and the initialization of the channel */
static void UtAdf_Set_DmaMocks( void )
{
    utAdf_GpdmaInitResult = GPDMA_REQUEST_OK;
    Gpdma_Get_DefaultConfig_StubWithCallback( UtAdf_GpdmaDefaultStub );
    Gpdma_Init_StubWithCallback( UtAdf_GpdmaInitStub );
}


/** Initializes the module in the DMA mode, configures the filter and arms a stream of the channel 0 */
static void UtAdf_Start_DmaStream( adf_BufferMode_t bufferMode )
{
    adf_Config_t        config  = UtAdf_Get_Config();
    adf_StreamRequest_t request = UtAdf_Get_StreamRequest( bufferMode );

    config.XferMode = ADF_XFER_MODE_DMA;
    UtAdf_Init_Module( &config );
    UtAdf_Configure_Filter();

    UtAdf_Set_DmaMocks();
    Gpdma_Set_InterruptActive_ExpectAndReturn( GPDMA_PERIPH_1, GPDMA_CHANNEL_0, GPDMA_REQUEST_OK );
    Gpdma_Set_ChannelActive_ExpectAndReturn( GPDMA_PERIPH_1, GPDMA_CHANNEL_0, GPDMA_REQUEST_OK );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStart( &request ) );
}

#endif /* ADF1 */
