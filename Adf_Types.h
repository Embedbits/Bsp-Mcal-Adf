/**
 * \author Mr.Nobody
 * \defgroup Adf Adf
 * \brief Adf module
 */

/**
 * \author Mr.Nobody
 * \file Adf_Types.h
 * \ingroup Adf
 * \brief Adf module global types definition
 *
 * This file contains the types definitions used across the module and are
 * available for other modules through the Port file. STM32H5 has one ADF
 * instance (ADF1) with one serial interface, one digital filter and the sound
 * activity detector on the STM32H5E4, STM32H5E5, STM32H5F4 and STM32H5F5 lines
 * and no ADF at all on the other lines (every function returns an error there,
 * see the module README).
 *
 */

#ifndef ADF_ADF_TYPES_H
#define ADF_ADF_TYPES_H
/* ============================== INCLUDES ================================== */
#include "stdint.h"                         /* Module types definition        */
#include "Gpio_Port.h"                      /* GPIO Port module definitions   */
#include "Nvic_Port.h"                      /* NVIC Port module definitions   */
#include "Gpdma_Port.h"                     /* GPDMA Port module definitions  */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Null pointer definition */
#define ADF_NULL_PTR                        ( ( void* ) 0u )

/** Error mask: no error */
#define ADF_ERROR_NONE                      ( 0x00u )

/** Error mask: the receive FIFO of the filter was full, a sample was lost (the stream was not taken in time) */
#define ADF_ERROR_FIFO_OVERRUN              ( 0x01u )

/** Error mask: the reshape filter received a sample while processing the previous one (processing clock too slow) */
#define ADF_ERROR_RESHAPE_OVERRUN           ( 0x02u )

/** Error mask: a saturation occurred in the gain, reshape or high-pass stage */
#define ADF_ERROR_SATURATION                ( 0x04u )

/** Error mask: the serial interface saw no clock transition for the clock absence timeout */
#define ADF_ERROR_CLOCK_ABSENCE             ( 0x08u )

/** Error mask: a DMA transfer error was reported by the Gpdma module */
#define ADF_ERROR_DMA                       ( 0x10u )

/** Gain value selecting the highest gain that keeps a full-scale input without a saturation */
#define ADF_GAIN_AUTO                       ( INT16_MAX )

/** Highest count of samples of a stream (the DMA block size limit of 16 bits in bytes) */
#define ADF_STREAM_SAMPLE_CNT_MAX           ( 16383u )

/** Highest count of the discarded samples after a start */
#define ADF_DISCARD_CNT_MAX                 ( 255u )

/** Highest value of the minimum noise level of the sound activity detector (13 bits) */
#define ADF_SAD_NOISE_MIN_MAX               ( 8191u )

/** Highest value of the noise slope of the sound activity detector */
#define ADF_SAD_SLOPE_MAX                   ( 7u )

/** Kind of the serial data pin (encoded in the pin value) */
#define ADF_PIN_KIND_SD                     ( 0u )

/** Kind of the common clock pin (encoded in the pin value) */
#define ADF_PIN_KIND_CCK                    ( 1u )

/** Alternate function identification bit offset in an encoded pin value */
#define ADF_BIT_MASK_AF_BIT_OFFSET          ( 0u )

/** Pin identification bit offset in an encoded pin value */
#define ADF_BIT_MASK_PIN_BIT_OFFSET         ( 5u )

/** Port identification bit offset in an encoded pin value */
#define ADF_BIT_MASK_PORT_BIT_OFFSET        ( 10u )

/** Signal index bit offset in an encoded pin value */
#define ADF_BIT_MASK_INDEX_BIT_OFFSET       ( 15u )

/** Signal kind bit offset in an encoded pin value */
#define ADF_BIT_MASK_KIND_BIT_OFFSET        ( 18u )

/** Value of the unused pin items (every field set, never a valid pin) */
#define ADF_PIN_CODE_UNUSED                 ( 0x000FFFFFu )

/* ========================== EXPORTED MACROS =============================== */

/** Encode a serial data pin configuration into a single bit-mask */
#define ADF_SD_ENCODE( INDEX_ID, PORT_ID, PIN_ID, AF_ID ) \
            ( ( (uint32_t)ADF_PIN_KIND_SD << ADF_BIT_MASK_KIND_BIT_OFFSET  ) | \
              ( (uint32_t)(INDEX_ID)      << ADF_BIT_MASK_INDEX_BIT_OFFSET ) | \
              ( (uint32_t)(PORT_ID)       << ADF_BIT_MASK_PORT_BIT_OFFSET  ) | \
              ( (uint32_t)(PIN_ID)        << ADF_BIT_MASK_PIN_BIT_OFFSET   ) | \
              ( (uint32_t)(AF_ID)         << ADF_BIT_MASK_AF_BIT_OFFSET    )   )

/** Encode a common clock pin configuration into a single bit-mask */
#define ADF_CCK_ENCODE( INDEX_ID, PORT_ID, PIN_ID, AF_ID ) \
            ( ( (uint32_t)ADF_PIN_KIND_CCK << ADF_BIT_MASK_KIND_BIT_OFFSET  ) | \
              ( (uint32_t)(INDEX_ID)       << ADF_BIT_MASK_INDEX_BIT_OFFSET ) | \
              ( (uint32_t)(PORT_ID)        << ADF_BIT_MASK_PORT_BIT_OFFSET  ) | \
              ( (uint32_t)(PIN_ID)         << ADF_BIT_MASK_PIN_BIT_OFFSET   ) | \
              ( (uint32_t)(AF_ID)          << ADF_BIT_MASK_AF_BIT_OFFSET    )   )

/** Extract the signal kind from an encoded pin value */
#define ADF_BIT_MASK_DECODE_KIND( CODED_VAL ) \
            ( ( (uint32_t)(CODED_VAL) >> ADF_BIT_MASK_KIND_BIT_OFFSET ) & 0x03u )

/** Extract the signal index from an encoded pin value */
#define ADF_BIT_MASK_DECODE_INDEX( CODED_VAL ) \
            ( ( (uint32_t)(CODED_VAL) >> ADF_BIT_MASK_INDEX_BIT_OFFSET ) & 0x07u )

/** Extract the port identification from an encoded pin value */
#define ADF_BIT_MASK_DECODE_PORT( CODED_VAL ) \
            ( ( (uint32_t)(CODED_VAL) >> ADF_BIT_MASK_PORT_BIT_OFFSET ) & 0x1Fu )

/** Extract the pin identification from an encoded pin value */
#define ADF_BIT_MASK_DECODE_PIN( CODED_VAL ) \
            ( ( (uint32_t)(CODED_VAL) >> ADF_BIT_MASK_PIN_BIT_OFFSET ) & 0x1Fu )

/** Extract the alternate function identification from an encoded pin value */
#define ADF_BIT_MASK_DECODE_AF( CODED_VAL ) \
            ( ( (uint32_t)(CODED_VAL) >> ADF_BIT_MASK_AF_BIT_OFFSET ) & 0x1Fu )

/* ============================== TYPEDEFS ================================== */

/** Major version number of the module */
typedef uint8_t adf_MajorVersion_t;

/** Minor version number of the module */
typedef uint8_t adf_MinorVersion_t;

/** Patch version number of the module */
typedef uint8_t adf_PatchVersion_t;

/** Module version */
typedef struct
{
    adf_MajorVersion_t Major; /**< Major version number */
    adf_MinorVersion_t Minor; /**< Minor version number */
    adf_PatchVersion_t Patch; /**< Patch version number */
}   adf_ModuleVersion_t;

/** Result of a module request */
typedef enum
{
    ADF_REQUEST_OK = 0u, /**< The request succeeded                                           */
    ADF_REQUEST_ERROR    /**< The request failed (bad parameter, bad state, hardware timeout) */
}   adf_RequestState_t;

/** Generic active / inactive function state of the module */
typedef enum
{
    ADF_FUNCTION_INACTIVE = 0u, /**< The function is inactive */
    ADF_FUNCTION_ACTIVE         /**< The function is active   */
}   adf_FunctionState_t;

/** Generic active / inactive flag state of the module */
typedef enum
{
    ADF_FLAG_INACTIVE = 0u, /**< The flag is not set */
    ADF_FLAG_ACTIVE         /**< The flag is set     */
}   adf_FlagState_t;

/** List of the common clocks (ADF_CCK0, ADF_CCK1) of the ADF instance */
typedef enum
{
    ADF_CCK_0 = 0u, /**< Common clock 0                    */
    ADF_CCK_1,      /**< Common clock 1                    */
    ADF_CCK_CNT     /**< Number of the common clock items  */
}   adf_CckId_t;

/** Type of the serial interface */
typedef enum
{
    ADF_SITF_PDM = 0u,       /**< PDM compatible (LF_MASTER SPI): the clock is the output of the common clock    */
    ADF_SITF_SPI,            /**< Normal SPI: the clock is a common clock (output or input)                      */
    ADF_SITF_MANCHESTER,     /**< Manchester coded 1-wire interface, rising edge is 0 and falling edge is 1      */
    ADF_SITF_MANCHESTER_INV, /**< Manchester coded 1-wire interface, rising edge is 1 and falling edge is 0      */
    ADF_SITF_MODE_CNT        /**< Number of the serial interface type items                                      */
}   adf_SitfMode_t;

/** Source of the serial clock of the serial interface */
typedef enum
{
    ADF_SITF_CLOCK_CCK0 = 0u, /**< Common clock 0 (ADF_CCK0) */
    ADF_SITF_CLOCK_CCK1,      /**< Common clock 1 (ADF_CCK1) */
    ADF_SITF_CLOCK_CNT        /**< Number of the serial clock source items */
}   adf_SitfClock_t;

/** Direction of a common clock pin */
typedef enum
{
    ADF_CCK_OUTPUT = 0u, /**< Output: the clock is generated while the serial interface uses it, low otherwise */
    ADF_CCK_INPUT,       /**< Input: the clock is supplied from the outside                                    */
    ADF_CCK_MODE_CNT     /**< Number of the common clock direction items                                       */
}   adf_CckMode_t;

/** Kernel clock source of the ADF (the multiplexer of the Rcc module) */
typedef enum
{
    ADF_KERNEL_CLK_PLL1Q = 0u, /**< Output Q of the PLL1                           */
    ADF_KERNEL_CLK_PLL2P,      /**< Output P of the PLL2                           */
    ADF_KERNEL_CLK_PLL3P,      /**< Output P of the PLL3                           */
    ADF_KERNEL_CLK_CKIN,       /**< Clock input pin (audio clock)                  */
    ADF_KERNEL_CLK_LPCLK,      /**< Low-power clock domain (peripheral clock)      */
    ADF_KERNEL_CLK_CNT         /**< Number of the kernel clock source items        */
}   adf_KernelClk_t;

/** Data transfer mode of the stream */
typedef enum
{
    ADF_XFER_MODE_POLL = 0u, /**< The samples are read by Adf_Task                       */
    ADF_XFER_MODE_ISR,       /**< The samples are read by the interrupt of the filter    */
    ADF_XFER_MODE_DMA,       /**< The samples are moved by a Gpdma channel of the filter */
    ADF_XFER_MODE_CNT        /**< Number of the transfer mode items                      */
}   adf_XferMode_t;

/** Input of the digital filter: the edge of the serial clock that samples the bitstream */
typedef enum
{
    ADF_INPUT_SITF_RISING = 0u, /**< Bitstream sampled on the rising clock edge   */
    ADF_INPUT_SITF_FALLING,     /**< Bitstream sampled on the falling clock edge  */
    ADF_INPUT_CNT               /**< Number of the filter input items             */
}   adf_Input_t;

/** Order of the CIC (sinc) filter of the digital filter */
typedef enum
{
    ADF_CIC_SINC4 = 0u, /**< Sinc4, decimation 2 .. 76   */
    ADF_CIC_SINC5,      /**< Sinc5, decimation 2 .. 32   */
    ADF_CIC_CNT         /**< Number of the CIC order items */
}   adf_CicOrder_t;

/** Cut-off frequency of the high-pass filter, relative to the output sample rate FPCM */
typedef enum
{
    ADF_HIGHPASS_OFF = 0u, /**< The high-pass filter is bypassed                                              */
    ADF_HIGHPASS_0_000625, /**< 0.000625 x FPCM (5 Hz at 8 kHz, 10 Hz at 16 kHz, 30 Hz at 48 kHz)              */
    ADF_HIGHPASS_0_00125,  /**< 0.00125 x FPCM (10 Hz at 8 kHz, 20 Hz at 16 kHz, 60 Hz at 48 kHz)              */
    ADF_HIGHPASS_0_0025,   /**< 0.0025 x FPCM (20 Hz at 8 kHz, 40 Hz at 16 kHz, 120 Hz at 48 kHz)              */
    ADF_HIGHPASS_0_0095,   /**< 0.0095 x FPCM (76 Hz at 8 kHz, 152 Hz at 16 kHz, 456 Hz at 48 kHz)             */
    ADF_HIGHPASS_CNT       /**< Number of the high-pass filter items                                           */
}   adf_HighPass_t;

/** Resolution of the delivered samples */
typedef enum
{
    ADF_RESOLUTION_24 = 0u, /**< 24 significant bits, the bits 31..8 of the sample word                        */
    ADF_RESOLUTION_16,      /**< 16 significant bits, the bits 31..16 of the sample word (the rest is cleared) */
    ADF_RESOLUTION_CNT      /**< Number of the resolution items                                                */
}   adf_Resolution_t;

/** Acquisition mode of the digital filter */
typedef enum
{
    ADF_ACQ_CONTINUOUS = 0u, /**< Continuous acquisition                                      */
    ADF_ACQ_SINGLE,          /**< Single acquisition: one sample per start (or per trigger)   */
    ADF_ACQ_CNT              /**< Number of the acquisition mode items                        */
}   adf_AcqMode_t;

/** Trigger source of the acquisition of the digital filter */
typedef enum
{
    ADF_TRIGGER_NONE = 0u, /**< No trigger: the acquisition starts when the filter is started by software */
    ADF_TRIGGER_EXTI15,    /**< adf_trgi: EXTI line 15                                                    */
    ADF_TRIGGER_CNT        /**< Number of the trigger source items                                        */
}   adf_TriggerSrc_t;

/** Active edge of the trigger signal */
typedef enum
{
    ADF_TRIGGER_EDGE_RISING = 0u, /**< The rising edge starts the acquisition   */
    ADF_TRIGGER_EDGE_FALLING,     /**< The falling edge starts the acquisition  */
    ADF_TRIGGER_EDGE_CNT          /**< Number of the trigger edge items         */
}   adf_TriggerEdge_t;

/** Buffer mode of the stream */
typedef enum
{
    ADF_BUFFER_ONESHOT = 0u, /**< The buffer is filled once            */
    ADF_BUFFER_CIRCULAR,     /**< The buffer is filled again and again */
    ADF_BUFFER_MODE_CNT      /**< Number of the buffer mode items      */
}   adf_BufferMode_t;

/** State of the digital filter, see Adf_Get_FilterState */
typedef enum
{
    ADF_FILTER_STATE_STOPPED = 0u, /**< The filter is not active                       */
    ADF_FILTER_STATE_WAITING,      /**< The filter is active and waits for its trigger */
    ADF_FILTER_STATE_RUNNING,      /**< The filter is acquiring                        */
    ADF_FILTER_STATE_CNT           /**< Number of the filter state items               */
}   adf_FilterState_t;

/** Working mode of the sound activity detector */
typedef enum
{
    ADF_SAD_MODE_VOICE = 0u, /**< The threshold follows the estimated ambient noise, the sound level is compared to it  */
    ADF_SAD_MODE_SOUND,      /**< The threshold is the minimum noise level times the gain of the threshold item   */
    ADF_SAD_MODE_NOISE,      /**< The estimated noise level is compared to a fixed threshold (no hysteresis)      */
    ADF_SAD_MODE_CNT         /**< Number of the sound activity detector mode items                                */
}   adf_SadMode_t;

/** Size of a frame of the sound activity detector: the count of the samples of one sound level value */
typedef enum
{
    ADF_SAD_FRAME_8 = 0u, /**< 8 samples   */
    ADF_SAD_FRAME_16,     /**< 16 samples  */
    ADF_SAD_FRAME_32,     /**< 32 samples  */
    ADF_SAD_FRAME_64,     /**< 64 samples  */
    ADF_SAD_FRAME_128,    /**< 128 samples */
    ADF_SAD_FRAME_256,    /**< 256 samples */
    ADF_SAD_FRAME_512,    /**< 512 samples */
    ADF_SAD_FRAME_CNT     /**< Number of the frame size items */
}   adf_SadFrame_t;

/** Threshold of the sound activity detector above the noise level (the signal to noise threshold) */
typedef enum
{
    ADF_SAD_THRESHOLD_3_5_DB = 0u, /**< 3.5 dB above the level (x 1.5), the hysteresis is not possible */
    ADF_SAD_THRESHOLD_6_0_DB,      /**< 6.0 dB above the level (x 2)                                   */
    ADF_SAD_THRESHOLD_9_5_DB,      /**< 9.5 dB above the level (x 3)                                   */
    ADF_SAD_THRESHOLD_12_0_DB,     /**< 12.0 dB above the level (x 4)                                  */
    ADF_SAD_THRESHOLD_15_6_DB,     /**< 15.6 dB above the level (x 6)                                  */
    ADF_SAD_THRESHOLD_18_1_DB,     /**< 18.1 dB above the level (x 8)                                  */
    ADF_SAD_THRESHOLD_21_6_DB,     /**< 21.6 dB above the level (x 12)                                 */
    ADF_SAD_THRESHOLD_24_1_DB,     /**< 24.1 dB above the level (x 16)                                 */
    ADF_SAD_THRESHOLD_27_6_DB,     /**< 27.6 dB above the level (x 24)                                 */
    ADF_SAD_THRESHOLD_30_1_DB,     /**< 30.1 dB above the level (x 32)                                 */
    ADF_SAD_THRESHOLD_CNT          /**< Number of the threshold items                                  */
}   adf_SadThreshold_t;

/** Count of the frames that the initial noise level is learned from */
typedef enum
{
    ADF_SAD_LEARN_2 = 0u, /**< 2 frames  */
    ADF_SAD_LEARN_4,      /**< 4 frames  */
    ADF_SAD_LEARN_8,      /**< 8 frames  */
    ADF_SAD_LEARN_16,     /**< 16 frames */
    ADF_SAD_LEARN_32,     /**< 32 frames */
    ADF_SAD_LEARN_CNT     /**< Number of the learning frame count items */
}   adf_SadLearn_t;

/** Count of the frames that a sound may stay below the threshold before the detector leaves the sound state */
typedef enum
{
    ADF_SAD_HANGOVER_4 = 0u, /**< 4 frames   */
    ADF_SAD_HANGOVER_8,      /**< 8 frames   */
    ADF_SAD_HANGOVER_16,     /**< 16 frames  */
    ADF_SAD_HANGOVER_32,     /**< 32 frames  */
    ADF_SAD_HANGOVER_64,     /**< 64 frames  */
    ADF_SAD_HANGOVER_128,    /**< 128 frames */
    ADF_SAD_HANGOVER_256,    /**< 256 frames */
    ADF_SAD_HANGOVER_512,    /**< 512 frames */
    ADF_SAD_HANGOVER_CNT     /**< Number of the hangover items */
}   adf_SadHangover_t;

/** Capture of the samples of the filter while the sound activity detector is active */
typedef enum
{
    ADF_SAD_CAPTURE_NONE = 0u, /**< The samples are not transferred to the memory                             */
    ADF_SAD_CAPTURE_ON_SOUND,  /**< The samples are transferred while the detector is in the sound state      */
    ADF_SAD_CAPTURE_ALWAYS,    /**< The samples are transferred all the time (the detector only observes)     */
    ADF_SAD_CAPTURE_CNT        /**< Number of the capture items                                               */
}   adf_SadCapture_t;

/** State of the sound activity detector, see Adf_Get_SadState */
typedef enum
{
    ADF_SAD_IDLE = 0u,      /**< The detector is not enabled                                       */
    ADF_SAD_LEARNING,       /**< The detector learns the initial noise level, it cannot detect yet */
    ADF_SAD_MONITORING,     /**< The detector watches the signal                                   */
    ADF_SAD_SOUND_DETECTED, /**< The detector found a sound                                        */
    ADF_SAD_STATE_CNT       /**< Number of the sound activity detector state items                 */
}   adf_SadState_t;

/* ========================= PIN ENUMERATIONS, EARLY ========================= */
/* Adf_Pins.h uses the encode macros defined just above, and its items (adf_SdPin_t, adf_ClockPin_t)
 * are used by adf_Config_t below, so it is included here rather than at the end of this file. */
#include "Adf_Pins.h"                       /* Generated pin enumerations     */

/** Frequency type (Hz) */
typedef uint32_t adf_Frequency_Hz_t;

/** Sample type: the signed word of the filter data register (24 significant bits left aligned in the bits 31..8) */
typedef int32_t adf_Sample_t;

/** Count of the samples of a stream */
typedef uint32_t adf_SampleCnt_t;

/** Gain of the filter in the tenths of a decibel (the nearest lower step is used), or \ref ADF_GAIN_AUTO */
typedef int16_t adf_Gain_t;

/** Decimation ratio of the filter */
typedef uint16_t adf_Decimation_t;

/** Tolerance of the output rate in the thousandths */
typedef uint16_t adf_Permille_t;

/** Count of the samples discarded after a start */
typedef uint8_t adf_DiscardCnt_t;

/** Level of the sound activity detector (a sound level or a noise level, 15 bits) */
typedef uint16_t adf_Level_t;

/** Slope of the noise estimator of the sound activity detector (0 .. \ref ADF_SAD_SLOPE_MAX) */
typedef uint8_t adf_SadSlope_t;

/** Error bit mask (ADF_ERROR_*) */
typedef uint8_t adf_ErrorMask_t;

/** Interrupt priority type (forwarded to Nvic) */
typedef nvic_IrqPrio_t adf_IrqPrio_t;

/** DMA peripheral identification type (forwarded to Gpdma) */
typedef gpdma_PeriphId_t adf_DmaPeriphId_t;

/** DMA channel identification type (forwarded to Gpdma) */
typedef gpdma_ChannelId_t adf_DmaChannelId_t;

/** DMA channel priority type (forwarded to Gpdma) */
typedef gpdma_Priority_t adf_DmaPriority_t;

/** Callback reporting the half or the end of the stream buffer */
typedef void ( *adf_StreamCallback_t )( void );

/** Callback reporting an event of the sound activity detector (the state the detector is in) */
typedef void ( *adf_SadCallback_t )( adf_SadState_t sadState );

/** Callback reporting an error of the filter (ADF_ERROR_* bit mask) */
typedef void ( *adf_ErrorCallback_t )( adf_ErrorMask_t errorMask );

/** Configuration of the serial interface */
typedef struct
{
    adf_SitfMode_t     Mode;        /**< Interface type                                                      */
    adf_SitfClock_t    ClockSource; /**< Source of the serial clock                                          */
    adf_Frequency_Hz_t ClockHz;     /**< Serial (bit) clock; the symbol rate for the Manchester interface    */
}   adf_SitfConfig_t;

/** Configuration of the processing clock and of the common clocks */
typedef struct
{
    adf_Frequency_Hz_t MinProcClockHz;         /**< Lowest processing clock, 0: the lowest the interface allows */
    adf_CckMode_t      CckMode[ ADF_CCK_CNT ]; /**< Direction of the common clock pins                          */
}   adf_ClockConfig_t;

/** DMA channel of the filter */
typedef struct
{
    adf_DmaPeriphId_t  PeriphId;  /**< Gpdma peripheral of the transfer  */
    adf_DmaChannelId_t ChannelId; /**< Gpdma channel of the transfer     */
    adf_DmaPriority_t  Priority;  /**< Gpdma channel priority            */
}   adf_DmaConfig_t;

/** Configuration of the sound activity detector, see Adf_Set_SadConfig */
typedef struct
{
    adf_SadMode_t       Mode;        /**< Working mode of the detector                                           */
    adf_SadFrame_t      FrameSize;   /**< Samples of one sound level value                                       */
    adf_FunctionState_t Hysteresis;  /**< Lower threshold in the sound state (not with \ref ADF_SAD_MODE_NOISE)  */
    adf_SadThreshold_t  Threshold;   /**< Threshold above the noise level                                        */
    adf_Level_t         NoiseMin;    /**< Minimum noise level (0 .. \ref ADF_SAD_NOISE_MIN_MAX)                  */
    adf_SadLearn_t      LearnFrames; /**< Frames of the noise learning after the detector is enabled             */
    adf_SadSlope_t      NoiseSlope;  /**< Slope of the noise estimator (0 .. \ref ADF_SAD_SLOPE_MAX)             */
    adf_SadHangover_t   Hangover;    /**< Frames below the threshold before the sound state ends                 */
    adf_FunctionState_t EventOnExit; /**< The callback is called when the sound state ends as well               */
    adf_SadCapture_t    Capture;     /**< Transfer of the samples to the memory                                  */
}   adf_SadConfig_t;

/** Configuration of the module, see Adf_Init / Adf_Get_DefaultConfig */
typedef struct
{
    adf_KernelClk_t      KernelClkSource;        /**< Kernel clock source (Rcc multiplexer)        */
    adf_ClockConfig_t    Clock;                  /**< Processing clock and common clocks           */
    adf_SitfConfig_t     Sitf;                   /**< Serial interface                             */
    adf_SadConfig_t      Sad;                    /**< Sound activity detector                      */
    adf_XferMode_t       XferMode;               /**< Data transfer mode of the stream             */
    adf_DmaConfig_t      Dma;                    /**< DMA channel of the filter (DMA mode)         */
    adf_SdPin_t          SdPin;                  /**< Serial data pin, optional                    */
    adf_ClockPin_t       CckPin[ ADF_CCK_CNT ];  /**< Common clock pins, optional                  */
    adf_IrqPrio_t        IrqPriority;            /**< NVIC priority of the filter interrupt        */
    adf_StreamCallback_t StreamHalfCallback;     /**< Half of the stream buffer, optional          */
    adf_StreamCallback_t StreamCompleteCallback; /**< End of the stream buffer, optional           */
    adf_SadCallback_t    SadCallback;            /**< Sound activity event, optional               */
    adf_ErrorCallback_t  ErrorCallback;          /**< Error of the filter, optional                */
}   adf_Config_t;

/** Configuration of the digital filter, see Adf_Set_FilterConfig */
typedef struct
{
    adf_Input_t         Input;         /**< Edge of the serial clock that samples the bitstream                    */
    adf_Frequency_Hz_t  OutputRate;    /**< Requested output sample rate                                           */
    adf_Permille_t      RateTolerance; /**< Accepted difference of the achieved rate (thousandths)                 */
    adf_CicOrder_t      CicOrder;      /**< Order of the CIC filter                                                */
    adf_FunctionState_t Reshape;       /**< Reshape filter (decimation by 4) on / off                              */
    adf_HighPass_t      HighPass;      /**< High-pass filter corner                                                */
    adf_Gain_t          Gain;          /**< Gain, \ref ADF_GAIN_AUTO scales to the full range without a saturation */
    adf_Resolution_t    Resolution;    /**< Resolution of the delivered samples                                    */
    adf_DiscardCnt_t    DiscardCnt;    /**< Samples discarded after every start                                    */
    adf_AcqMode_t       AcqMode;       /**< Acquisition mode                                                       */
    adf_TriggerSrc_t    TriggerSrc;    /**< Trigger of the acquisition                                             */
    adf_TriggerEdge_t   TriggerEdge;   /**< Active edge of the trigger signal                                      */
}   adf_FilterConfig_t;

/** Request of a stream of the samples of the filter, see Adf_Set_StreamStart */
typedef struct
{
    adf_Sample_t     * Buffer;     /**< Buffer of the samples                      */
    adf_SampleCnt_t    SampleCnt;  /**< Count of the samples of the buffer         */
    adf_BufferMode_t   BufferMode; /**< One shot or circular buffer                */
}   adf_StreamRequest_t;

#endif /* ADF_ADF_TYPES_H */
