/**
 * \author Mr.Nobody
 * \file Adf.h
 * \ingroup Adf
 * \brief Adf module private declarations
 *
 * Internal state and helpers of the module, not part of the public interface
 * (Adf_Port.h). Shared between Adf.c, Adf_Acq.c, Adf_Sad.c and the unit tests.
 *
 */
#ifndef ADF_ADF_H
#define ADF_ADF_H
/* ============================== INCLUDES ================================== */
#include "Adf_Port.h"                       /* Own port file include          */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Highest value of the PROCDIV field plus one (processing clock divider) */
#define ADF_PROC_DIV_MAX                    ( 128u )

/** Highest value of the CCKDIV field plus one (common clock divider) */
#define ADF_CCK_DIV_MAX                     ( 16u )

/** Lowest decimation ratio of the main CIC filter */
#define ADF_CIC_DECIMATION_MIN              ( 2u )

/** Decimation ratio of the reshape filter */
#define ADF_RESHAPE_DECIMATION              ( 4u )

/** Processing clock cycles that the reshape filter needs for one sample */
#define ADF_RESHAPE_CYCLE_CNT               ( 24u )

/** Default accepted difference of the output rate (thousandths) */
#define ADF_RATE_TOLERANCE_DEFAULT          ( 10u )

/** Accepted difference of the common clock (thousandths) */
#define ADF_CLOCK_TOLERANCE_PERMILLE        ( 10u )

/** Highest accepted difference of the output rate (thousandths) */
#define ADF_RATE_TOLERANCE_MAX              ( 1000u )

/** Denominator of the thousandths */
#define ADF_PERMILLE_DENOMINATOR            ( 1000u )

/** Lowest ratio between the processing clock and the bit clock for the PDM (LF_MASTER) interface */
#define ADF_PROC_RATIO_PDM                  ( 2u )

/** Lowest ratio between the processing clock and the bit clock for the SPI interface */
#define ADF_PROC_RATIO_SPI                  ( 4u )

/** Lowest ratio between the processing clock and the symbol rate for the Manchester interface */
#define ADF_PROC_RATIO_MANCHESTER           ( 7u )

/** Highest bit clock of the PDM (LF_MASTER) interface (Hz) */
#define ADF_BIT_CLOCK_MAX_PDM_HZ            ( 5000000u )

/** Highest bit clock of the SPI interface (Hz) */
#define ADF_BIT_CLOCK_MAX_SPI_HZ            ( 25000000u )

/** Highest symbol rate of the Manchester interface (Hz) */
#define ADF_BIT_CLOCK_MAX_MANCHESTER_HZ     ( 20000000u )

/** Default interrupt priority of the filter interrupt */
#define ADF_IRQ_PRIORITY_DEFAULT            ( 5u )

/** Default bit clock of the serial interface (a PDM microphone) */
#define ADF_BIT_CLOCK_DEFAULT_HZ            ( 2048000u )

/** Default minimum noise level of the sound activity detector */
#define ADF_SAD_NOISE_MIN_DEFAULT           ( 100u )

/** Default noise slope of the sound activity detector (typical for the frame of 512 samples at 16 kHz) */
#define ADF_SAD_SLOPE_DEFAULT               ( 6u )

/* ============================== TYPEDEFS ================================== */

/** Divider of the clock generator (the PROCDIV / CCKDIV field value plus one) */
typedef uint32_t adf_ClockDiv_t;

/** Value of the SCALE field of the filter (gain code) */
typedef uint32_t adf_ScaleCode_t;

/** Step of the gain (0 is the lowest gain of the device, every step is half of a bit shift) */
typedef uint32_t adf_GainStep_t;

/** Run-time state of the module */
typedef struct
{
    adf_FunctionState_t Initialized;    /**< The module was configured by Adf_Init                          */
    adf_Config_t        Config;         /**< Copy of the configuration passed to Adf_Init                   */
    adf_Frequency_Hz_t  KernelClkHz;    /**< Kernel clock frequency                                         */
    adf_Frequency_Hz_t  ProcClkHz;      /**< Processing clock frequency                                     */
    adf_Frequency_Hz_t  CckClkHz;       /**< Frequency of the common clock outputs                          */
    adf_FunctionState_t Configured;     /**< The filter was configured by Adf_Set_FilterConfig              */
    adf_FilterConfig_t  Filter;         /**< Copy of the configuration of the filter                        */
    adf_Frequency_Hz_t  OutputRate;     /**< Achieved output rate                                           */
    adf_Decimation_t    CicDecimation;  /**< Decimation ratio of the main CIC filter                        */
    adf_FunctionState_t StreamActive;   /**< A stream is armed                                              */
    adf_Sample_t      * StreamBuffer;   /**< Buffer of the stream                                           */
    adf_SampleCnt_t     StreamCnt;      /**< Count of the samples of the stream buffer                      */
    adf_SampleCnt_t     StreamPos;      /**< Count of the samples written to the buffer (POLL / ISR mode)   */
    adf_BufferMode_t    StreamMode;     /**< Buffer mode of the stream                                      */
    adf_ErrorMask_t     ErrorMask;      /**< Errors since the last start of a stream                        */
    adf_FunctionState_t DmaChannelInit; /**< The Gpdma channel of the filter was initialized                */
    adf_FunctionState_t Acquiring;      /**< The acquisition was started                                    */
    adf_SadConfig_t     Sad;            /**< Configuration of the sound activity detector                   */
    adf_FunctionState_t SadProgrammed;  /**< The registers of the detector hold \ref Sad                    */
    adf_FunctionState_t SadActive;      /**< The sound activity detector is enabled                         */
}   adf_ModuleData_t;

/* ========================= EXPORTED VARIABLES ============================= */

/* ======================== EXPORTED FUNCTIONS ============================== */

adf_ModuleData_t *  AdfPriv_Get_Data            ( void );
adf_RequestState_t  AdfPriv_Get_FilterActive    ( adf_FlagState_t * const filterActive );
adf_RequestState_t  AdfPriv_Calc_ClockDividers  ( adf_Frequency_Hz_t kernelClkHz,
                                                  adf_Frequency_Hz_t procClkMinHz,
                                                  adf_Frequency_Hz_t cckClkHz,
                                                  adf_ClockDiv_t cckDivMin,
                                                  adf_ClockDiv_t * const procDiv,
                                                  adf_ClockDiv_t * const cckDiv );
adf_RequestState_t  AdfPriv_Calc_Decimation     ( adf_Frequency_Hz_t inputRate,
                                                  adf_Frequency_Hz_t outputRate,
                                                  adf_Permille_t tolerance,
                                                  adf_CicOrder_t cicOrder,
                                                  adf_FunctionState_t reshape,
                                                  adf_Decimation_t * const decimation );
adf_Frequency_Hz_t  AdfPriv_Calc_OutputRate     ( adf_Frequency_Hz_t inputRate,
                                                  adf_Decimation_t decimation,
                                                  adf_FunctionState_t reshape );
adf_ScaleCode_t     AdfPriv_Calc_GainCode       ( adf_CicOrder_t cicOrder,
                                                  adf_Decimation_t decimation,
                                                  adf_FunctionState_t reshape );
adf_ScaleCode_t     AdfPriv_Get_ScaleCode       ( adf_GainStep_t step );
adf_RequestState_t  AdfAcq_Init                 ( void );
void                AdfAcq_Deinit               ( void );
void                AdfAcq_Drain                ( void );
void                AdfAcq_Service              ( void );
void                AdfAcq_Update_Ier           ( void );
adf_RequestState_t  AdfSad_Check_Config         ( const adf_SadConfig_t * const sadConfig );
adf_RequestState_t  AdfSad_Disable              ( void );
void                AdfSad_Service              ( void );

#endif /* ADF_ADF_H */
