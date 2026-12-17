/**
 * \author Mr.Nobody
 * \file Adf.c
 * \ingroup Adf
 * \brief Adf module source file (STM32H5 lines with the ADF peripheral)
 *
 * Module management, clock generator and serial interface, digital filter configuration
 * (CIC order and decimation search, reshape filter, high-pass filter, gain) and pins of the
 * audio digital filter. The acquisition, the stream and the interrupt are in Adf_Acq.c, the
 * sound activity detector is in Adf_Sad.c. STM32H5 has the ADF1 peripheral on the STM32H5E4,
 * H5E5, H5F4 and H5F5 lines only: on the other lines every exported function checks it
 * (defined(ADF1)) and only returns ADF_REQUEST_ERROR (Adf_Get_ModuleVersion returns the
 * version).
 *
 */
/* ============================== INCLUDES ================================== */
#include "Adf.h"                            /* Own private declarations       */
#include "Adf_Reg.h"                        /* Module Reg component header    */
#include "Stm32.h"                          /* Device registers definition    */
#include "Rcc_Port.h"                       /* RCC Port module definitions    */
#include "Gpio_Port.h"                      /* GPIO Port module definitions   */

/* ========================== PRIVATE DECLARATIONS =========================== */

/** \brief Module version, major number */
#define ADF_VERSION_MAJOR    ( 1u )

/** \brief Module version, minor number */
#define ADF_VERSION_MINOR    ( 0u )

/** \brief Module version, patch number */
#define ADF_VERSION_PATCH    ( 0u )

#if defined(ADF1)

/** \brief SITFMOD field value: LF_MASTER SPI mode (PDM compatible) */
#define ADF_SITFMOD_LF_MASTER           ( 0u )

/** \brief SITFMOD field value: normal SPI mode */
#define ADF_SITFMOD_SPI                 ( 1u )

/** \brief SITFMOD field value: Manchester mode, rising edge is 0 */
#define ADF_SITFMOD_MANCHESTER          ( 2u )

/** \brief SITFMOD field value: Manchester mode, rising edge is 1 */
#define ADF_SITFMOD_MANCHESTER_INV      ( 3u )

/** \brief SCKSRC field value: common clock 0 */
#define ADF_SCKSRC_CCK0                 ( 0u )

/** \brief SCKSRC field value: common clock 1 */
#define ADF_SCKSRC_CCK1                 ( 1u )

/** \brief STH field value without a Manchester decoding (the reset value, the longest clock absence timeout) */
#define ADF_STH_DEFAULT                 ( 31u )

/** \brief Lowest valid STH field value */
#define ADF_STH_MIN                     ( 4u )

/** \brief Highest valid STH field value */
#define ADF_STH_MAX                     ( 31u )

/** \brief Numerator factor of the processing clock in the Manchester STH formula */
#define ADF_STH_NUM_PROC                ( 4u )

/** \brief Numerator factor of the symbol rate in the Manchester STH formula */
#define ADF_STH_NUM_SYMBOL              ( 3u )

/** \brief Denominator factor of the symbol rate in the Manchester STH formula */
#define ADF_STH_DEN_SYMBOL              ( 6u )

/** \brief DATSRC field value: bitstream matrix */
#define ADF_DATSRC_BSMX                 ( 0u )

/** \brief RSFLTD field value: reshape filter decimation by four */
#define ADF_RSFLTD_BY_4                 ( 0u )

/** \brief Divisor that rounds an integer division to the nearest value (half of the denominator) */
#define ADF_ROUND_DIVISOR               ( 2u )

/** \brief Number of the gain steps of the SCALE field (the step is half of a bit shift) */
#define ADF_GAIN_STEP_CNT               ( 41u )

/** \brief Gain step of the 0 dB gain */
#define ADF_GAIN_STEP_ZERO              ( 16u )

/** \brief Gain steps per bit of the data (every second step is a shift by one bit) */
#define ADF_GAIN_STEPS_PER_BIT          ( 2u )

/** \brief SCALE field value of the lowest gain step */
#define ADF_SCALE_CODE_MIN              ( 32u )

/** \brief Difference between the SCALE field value and the gain step of the negative gains */
#define ADF_SCALE_CODE_NEG_OFFSET       ( 32u )

/** \brief Multiplier of an even gain step (the gain is a power of two) */
#define ADF_GAIN_MUL_EVEN               ( 2u )

/** \brief Multiplier of an odd gain step (the gain is 1.5 times a power of two) */
#define ADF_GAIN_MUL_ODD                ( 3u )

/** \brief Shift that turns the gain multiplier and the bit shift into the comparison against the data range */
#define ADF_GAIN_HEADROOM_SHIFT         ( 8u )

/** \brief Bits of the data without the reshape filter (the saturation limit of the gain stage) */
#define ADF_DATA_BITS_PLAIN             ( 24u )

/** \brief Bits of the data with the reshape filter (the reshape filter needs two bits of headroom) */
#define ADF_DATA_BITS_RESHAPE           ( 22u )

/** \brief Highest full scale of the CIC output that the gain search can handle */
#define ADF_GAIN_FULLSCALE_MAX          ( (uint64_t)1u << 40u )

/** \brief Mask of the status flags that are cleared by writing one */
#define ADF_ISR_CLEAR_ALL               ( MDF_DFLTISR_DOVRF  | MDF_DFLTISR_SDDETF | MDF_DFLTISR_RFOVRF | \
                                          MDF_DFLTISR_CKABF  | MDF_DFLTISR_SATF   | MDF_DFLTISR_SDLVLF   )

/** \brief Lowest of the gains in the tenths of a decibel, ascending, index is the gain step */
#define ADF_GAIN_TENTH_DB_LIST \
    -482, -446, -421, -386, -361, -326, -301, -266, -241, -206, -181, -145, -120, -85, -60, -25, 0, \
    35, 60, 95, 120, 156, 181, 216, 241, 276, 301, 336, 361, 396, 421, 457, 482, 517, 542, 577, 602, \
    637, 662, 697, 722

/** \brief Largest decimation ratio of every CIC order (rows: adf_CicOrder_t) */
#define ADF_CIC_DECIMATION_MAX_LIST \
    76u, 32u

/** \brief CICMOD field value of every CIC order (rows: adf_CicOrder_t) */
#define ADF_CIC_MODE_CODE_LIST \
    4u, 5u

/** \brief Power of the decimation ratio that is the DC gain of every CIC order (rows: adf_CicOrder_t) */
#define ADF_CIC_ORDER_EXPONENT_LIST \
    4u, 5u

/** \brief Plan of the clock generator and of the serial interface (calculated before a register is written) */
typedef struct
{
    adf_ClockDiv_t      ProcDiv;                  /**< Processing clock divider (1 .. 128)                    */
    adf_ClockDiv_t      CckDiv;                   /**< Common clock divider (1 .. 16)                         */
    adf_Frequency_Hz_t  ProcClkHz;                /**< Processing clock frequency                             */
    adf_Frequency_Hz_t  CckClkHz;                 /**< Common clock frequency, 0 when no clock is generated   */
    adf_FunctionState_t CckEnable[ ADF_CCK_CNT ]; /**< The common clock output generates the clock            */
    uint32_t            Sth;                      /**< Value of the STH field of the serial interface         */
}   adf_ClockPlan_t;

/** \brief Properties of a serial interface type */
typedef struct
{
    uint32_t           Code;       /**< Value of the SITFMOD field                                    */
    uint32_t           ProcRatio;  /**< Lowest ratio of the processing clock to the bit clock         */
    adf_Frequency_Hz_t MaxClockHz; /**< Highest bit clock                                             */
}   adf_SitfModeInfo_t;

/* =========================== LOCAL VARIABLES ============================== */

/** \brief State of the module */
static adf_ModuleData_t adf_Data;

/** \brief State of the module after the deinitialization */
static const adf_ModuleData_t adf_EmptyData = { ADF_FUNCTION_INACTIVE };

/** \brief Rcc peripheral identification of the kernel clock sources, indexed by adf_KernelClk_t */
static const rcc_PeriphId_t adf_KernelClkPeriph[ ADF_KERNEL_CLK_CNT ] =
{
    RCC_PERIPH_ADF1_PLL1Q, /**< ADF_KERNEL_CLK_PLL1Q */
    RCC_PERIPH_ADF1_PLL2P, /**< ADF_KERNEL_CLK_PLL2P */
    RCC_PERIPH_ADF1_PLL3P, /**< ADF_KERNEL_CLK_PLL3P */
    RCC_PERIPH_ADF1_CKIN,  /**< ADF_KERNEL_CLK_CKIN  */
    RCC_PERIPH_ADF1_LPCLK, /**< ADF_KERNEL_CLK_LPCLK */
};

_Static_assert( ( sizeof( adf_KernelClkPeriph ) / sizeof( rcc_PeriphId_t ) ) == ADF_KERNEL_CLK_CNT,
                 "Adf: adf_KernelClkPeriph has incorrect size." );


/** \brief Properties of the serial interface types, indexed by adf_SitfMode_t */
static const adf_SitfModeInfo_t adf_SitfModeInfo[ ADF_SITF_MODE_CNT ] =
{
    { ADF_SITFMOD_LF_MASTER,      ADF_PROC_RATIO_PDM,        ADF_BIT_CLOCK_MAX_PDM_HZ         }, /* PDM            */
    { ADF_SITFMOD_SPI,            ADF_PROC_RATIO_SPI,        ADF_BIT_CLOCK_MAX_SPI_HZ         }, /* SPI            */
    { ADF_SITFMOD_MANCHESTER,     ADF_PROC_RATIO_MANCHESTER, ADF_BIT_CLOCK_MAX_MANCHESTER_HZ  }, /* MANCHESTER     */
    { ADF_SITFMOD_MANCHESTER_INV, ADF_PROC_RATIO_MANCHESTER, ADF_BIT_CLOCK_MAX_MANCHESTER_HZ  }, /* MANCHESTER_INV */
};

_Static_assert( ( sizeof( adf_SitfModeInfo ) / sizeof( adf_SitfModeInfo_t ) ) == ADF_SITF_MODE_CNT,
                 "Adf: adf_SitfModeInfo has incorrect size." );


/** \brief SCKSRC field value of the serial clock sources, indexed by adf_SitfClock_t */
static const uint32_t adf_SckSrcCode[ ADF_SITF_CLOCK_CNT ] =
{
    ADF_SCKSRC_CCK0, /**< ADF_SITF_CLOCK_CCK0 */
    ADF_SCKSRC_CCK1, /**< ADF_SITF_CLOCK_CCK1 */
};

_Static_assert( ( sizeof( adf_SckSrcCode ) / sizeof( uint32_t ) ) == ADF_SITF_CLOCK_CNT,
                 "Adf: adf_SckSrcCode has incorrect size." );


/** \brief Enable bit of the common clock outputs, indexed by adf_CckId_t */
static const uint32_t adf_CckEnableMask[ ADF_CCK_CNT ] =
{
    MDF_CKGCR_CCK0EN, /**< ADF_CCK_0 */
    MDF_CKGCR_CCK1EN, /**< ADF_CCK_1 */
};

_Static_assert( ( sizeof( adf_CckEnableMask ) / sizeof( uint32_t ) ) == ADF_CCK_CNT,
                 "Adf: adf_CckEnableMask has incorrect size." );


/** \brief Direction bit of the common clock pins (set: output), indexed by adf_CckId_t */
static const uint32_t adf_CckDirMask[ ADF_CCK_CNT ] =
{
    MDF_CKGCR_CCK0DIR, /**< ADF_CCK_0 */
    MDF_CKGCR_CCK1DIR, /**< ADF_CCK_1 */
};

_Static_assert( ( sizeof( adf_CckDirMask ) / sizeof( uint32_t ) ) == ADF_CCK_CNT,
                 "Adf: adf_CckDirMask has incorrect size." );


/** \brief CICMOD field value of the CIC orders, indexed by adf_CicOrder_t (the single Sinc4 and Sinc5 filter) */
static const uint32_t adf_CicModeCode[ ADF_CIC_CNT ] = { ADF_CIC_MODE_CODE_LIST };

_Static_assert( ( sizeof( adf_CicModeCode ) / sizeof( uint32_t ) ) == ADF_CIC_CNT,
                 "Adf: adf_CicModeCode has incorrect size." );


/** \brief Largest decimation ratio of the CIC filter, indexed by adf_CicOrder_t */
static const uint32_t adf_CicDecimationMax[ ADF_CIC_CNT ] = { ADF_CIC_DECIMATION_MAX_LIST };

/** \brief Exponent of the CIC DC gain (the gain is the decimation ratio to this power), indexed by adf_CicOrder_t */
static const uint32_t adf_CicOrderExponent[ ADF_CIC_CNT ] = { ADF_CIC_ORDER_EXPONENT_LIST };

/** \brief Gain of every gain step in the tenths of a decibel, indexed by the gain step */
static const adf_Gain_t adf_GainTenthDb[ ADF_GAIN_STEP_CNT ] = { ADF_GAIN_TENTH_DB_LIST };

_Static_assert( ( sizeof( adf_GainTenthDb ) / sizeof( adf_Gain_t ) ) == ADF_GAIN_STEP_CNT,
                 "Adf: adf_GainTenthDb has incorrect size." );

/** \brief HPFC field value of the high-pass corners, indexed by adf_HighPass_t (the bypass uses the lowest corner) */
static const uint32_t adf_HighPassCode[ ADF_HIGHPASS_CNT ] = { 0u, 0u, 1u, 2u, 3u };

_Static_assert( ( sizeof( adf_HighPassCode ) / sizeof( uint32_t ) ) == ADF_HIGHPASS_CNT,
                 "Adf: adf_HighPassCode has incorrect size." );

/* ========================== PRIVATE FUNCTIONS ============================== */

/**
 * \brief Configures one GPIO pin as the ADF alternate function decoded from an encoded pin value.
 *
 * \param portId  [in] : Decoded port.
 * \param pinId   [in] : Decoded pin.
 * \param altFunc [in] : Decoded alternate function.
 * \param pull    [in] : Pull resistor of the pin.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR when the GPIO module rejects the configuration.
 */
static adf_RequestState_t AdfPriv_InitAltFuncGpio( gpio_PortId_t portId,
                                                   gpio_PinId_t pinId,
                                                   gpio_AltFunction_t altFunc,
                                                   gpio_PinPullCfg_t pull )
{
    adf_RequestState_t  retState  = ADF_REQUEST_ERROR;
    gpio_RequestState_t gpioState = GPIO_REQUEST_ERROR;
    gpio_Config_t       gpioConfig;

    gpioConfig.PortId         = portId;
    gpioConfig.PinId          = pinId;
    gpioConfig.PinMode        = GPIO_PIN_MODE_ALTERNATE;
    gpioConfig.PinPull        = pull;
    gpioConfig.PinSpeed       = GPIO_PIN_SPEED_VERY_HIGH;
    gpioConfig.PinOutType     = GPIO_PIN_OUTPUT_PUSHPULL;
    gpioConfig.PinAltFunction = altFunc;
    gpioConfig.PinActiveLevel = GPIO_PIN_LEVEL_HIGH;
    gpioState                 = Gpio_Init( &gpioConfig );

    if( GPIO_REQUEST_OK == gpioState )
    {
        retState = ADF_REQUEST_OK;
    }
    else
    {
        /* Gpio rejected the configuration */
        retState = ADF_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks the configuration of the serial interface.
 *
 * \param sitfConfig [in] : Configuration of the interface.
 * \param cckMode    [in] : Direction of the common clock pins.
 *
 * \return ADF_REQUEST_OK for a valid configuration, ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfPriv_Check_SitfConfig( const adf_SitfConfig_t * const sitfConfig,
                                                    const adf_CckMode_t * const cckMode )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

    if( ( ADF_SITF_MODE_CNT  > sitfConfig->Mode        ) &&
        ( ADF_SITF_CLOCK_CNT > sitfConfig->ClockSource )    )
    {
        if( ( 0u                                              == sitfConfig->ClockHz ) ||
            ( adf_SitfModeInfo[ sitfConfig->Mode ].MaxClockHz <  sitfConfig->ClockHz )    )
        {
            /* Zero clock or a clock above the limit of the interface type */
            retState = ADF_REQUEST_ERROR;
        }
        else if( ( ADF_SITF_PDM   == sitfConfig->Mode                   ) &&
                 ( ADF_CCK_OUTPUT != cckMode[ sitfConfig->ClockSource ] )    )
        {
            /* The PDM interface needs the clock that the module generates on a common clock pin */
            retState = ADF_REQUEST_ERROR;
        }
        else
        {
            retState = ADF_REQUEST_OK;
        }
    }
    else
    {
        /* Unknown interface type or clock source */
        retState = ADF_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks that a pin item is the unused item or a pin of the expected signal.
 *
 * \param pinCode    [in] : Pin item.
 * \param unusedCode [in] : Unused item of the list.
 * \param kind       [in] : Expected kind of the signal (ADF_PIN_KIND_*).
 * \param index      [in] : Expected index of the signal.
 *
 * \return ADF_REQUEST_OK for an unused pin or a pin of the expected signal, ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfPriv_Check_Pin( uint32_t pinCode, uint32_t unusedCode, uint32_t kind, uint32_t index )
{
    adf_RequestState_t retState  = ADF_REQUEST_ERROR;
    const uint32_t     pinKind   = ADF_BIT_MASK_DECODE_KIND( pinCode );
    const uint32_t     pinIndex  = ADF_BIT_MASK_DECODE_INDEX( pinCode );

    if( unusedCode == pinCode )
    {
        retState = ADF_REQUEST_OK;
    }
    else if( ( kind  == pinKind  ) &&
             ( index == pinIndex )    )
    {
        retState = ADF_REQUEST_OK;
    }
    else
    {
        /* The pin belongs to another signal */
        retState = ADF_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks the pins and the DMA channel of a configuration.
 *
 * \param config [in] : Configuration of the module.
 *
 * \return ADF_REQUEST_OK for a valid configuration, ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfPriv_Check_PinsAndDma( const adf_Config_t * const config )
{
    adf_RequestState_t       retState = ADF_REQUEST_OK;
    const adf_RequestState_t sdState  = AdfPriv_Check_Pin( config->SdPin, ADF_SD_PIN_UNUSED, ADF_PIN_KIND_SD, 0u );

    if( ADF_REQUEST_ERROR == sdState )
    {
        retState = ADF_REQUEST_ERROR;
    }
    else
    {
        /* The serial data pin is unused or it is the pin of the interface */
    }

    for( adf_CckId_t cckId = ADF_CCK_0; ADF_CCK_CNT > cckId; cckId++ )
    {
        const adf_RequestState_t cckState = AdfPriv_Check_Pin( config->CckPin[ cckId ],
                                                               ADF_CLOCK_PIN_UNUSED,
                                                               ADF_PIN_KIND_CCK,
                                                               cckId );

        if( ( ADF_REQUEST_ERROR == cckState                       ) ||
            ( ADF_CCK_MODE_CNT  <= config->Clock.CckMode[ cckId ] )    )
        {
            retState = ADF_REQUEST_ERROR;
        }
        else
        {
            /* The common clock pin is unused or it is the pin of this clock, the direction is known */
        }
    }

    if( ( ADF_XFER_MODE_DMA    == config->XferMode           ) &&
        ( ( GPDMA_PERIPH_CNT   <= config->Dma.PeriphId  ) ||
          ( GPDMA_CHANNEL_CNT  <= config->Dma.ChannelId ) ||
          ( GPDMA_PRIORITY_CNT <= config->Dma.Priority  )    )    )
    {
        retState = ADF_REQUEST_ERROR;
    }
    else
    {
        /* The DMA channel is not used or it is valid */
    }

    return ( retState );
}


/**
 * \brief Checks the configuration of the module (nothing is written).
 *
 * \param config [in] : Configuration of the module.
 *
 * \return ADF_REQUEST_OK for a valid configuration, ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfPriv_Check_Config( const adf_Config_t * const config )
{
    adf_RequestState_t retState = ADF_REQUEST_OK;

    if( ( ADF_KERNEL_CLK_CNT <= config->KernelClkSource ) ||
        ( ADF_XFER_MODE_CNT  <= config->XferMode        )    )
    {
        retState = ADF_REQUEST_ERROR;
    }
    else
    {
        retState = AdfPriv_Check_PinsAndDma( config );
    }

    if( ADF_REQUEST_OK == retState )
    {
        retState = AdfPriv_Check_SitfConfig( &config->Sitf, config->Clock.CckMode );
    }
    else
    {
        /* The kernel clock, the transfer mode, a pin or the DMA channel is invalid */
    }

    if( ADF_REQUEST_OK == retState )
    {
        retState = AdfSad_Check_Config( &config->Sad );
    }
    else
    {
        /* A previous check failed */
    }

    return ( retState );
}


/**
 * \brief Calculates the clock plan: the dividers of the clock generator and the STH field of the
 *        serial interface (nothing is written).
 *
 * \param config      [in]  : Configuration of the module (valid, see AdfPriv_Check_Config).
 * \param kernelClkHz [in]  : Kernel clock frequency.
 * \param plan        [out] : Calculated plan.
 *
 * \return ADF_REQUEST_OK when the clocks can be made for the configured interface, ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfPriv_Plan_Clocks( const adf_Config_t * const config,
                                               adf_Frequency_Hz_t kernelClkHz,
                                               adf_ClockPlan_t * const plan )
{
    adf_RequestState_t             retState   = ADF_REQUEST_OK;
    adf_ClockPlan_t                newPlan    = { 0u };
    const adf_SitfConfig_t * const sitf       = &config->Sitf;
    const uint32_t                 ratio      = adf_SitfModeInfo[ sitf->Mode ].ProcRatio;
    const uint64_t                 need       = (uint64_t)ratio * sitf->ClockHz;
    adf_Frequency_Hz_t             procClkMin = config->Clock.MinProcClockHz;
    adf_Frequency_Hz_t             cckClk     = 0u;
    adf_ClockDiv_t                 cckDivMin  = 1u;

    if( (uint64_t)UINT32_MAX < need )
    {
        /* The requirement does not fit the frequency type */
        retState = ADF_REQUEST_ERROR;
    }
    else if( (uint64_t)procClkMin < need )
    {
        procClkMin = (adf_Frequency_Hz_t)need;
    }
    else
    {
        /* The lowest processing clock of the configuration is above the requirement */
    }

    if( ( ADF_SITF_MANCHESTER >  sitf->Mode                                 ) &&
        ( ADF_CCK_OUTPUT      == config->Clock.CckMode[ sitf->ClockSource ] )    )
    {
        /* The common clock output is generated by the module for the interface */
        cckClk                                      = sitf->ClockHz;
        cckDivMin                                   = ratio;
        newPlan.CckEnable[ sitf->ClockSource ]      = ADF_FUNCTION_ACTIVE;
    }
    else
    {
        /* The clock comes from the outside or the interface has no clock pin, the module generates no clock */
    }

    if( ADF_REQUEST_OK == retState )
    {
        retState = AdfPriv_Calc_ClockDividers( kernelClkHz,
                                               procClkMin,
                                               cckClk,
                                               cckDivMin,
                                               &newPlan.ProcDiv,
                                               &newPlan.CckDiv );
    }
    else
    {
        /* The configuration is rejected */
    }

    if( ADF_REQUEST_OK == retState )
    {
        newPlan.ProcClkHz = kernelClkHz / newPlan.ProcDiv;

        if( 0u != cckClk )
        {
            newPlan.CckClkHz = newPlan.ProcClkHz / newPlan.CckDiv;
        }
        else
        {
            newPlan.CckClkHz = 0u;
        }
    }
    else
    {
        /* The dividers cannot be calculated */
    }

    newPlan.Sth = ADF_STH_DEFAULT;

    if( ( ADF_REQUEST_OK      == retState   ) &&
        ( ADF_SITF_MANCHESTER <= sitf->Mode )    )
    {
        const uint64_t symbol    = sitf->ClockHz;
        const uint64_t procPart  = ( ADF_STH_NUM_PROC * (uint64_t)newPlan.ProcClkHz );
        const uint64_t numerator = ( procPart + ( ADF_STH_NUM_SYMBOL * symbol ) );
        const uint64_t sth       = ( numerator / ( ADF_STH_DEN_SYMBOL * symbol ) ) - 1u;

        if( ( (uint64_t)ADF_STH_MIN <= sth ) &&
            ( (uint64_t)ADF_STH_MAX >= sth )    )
        {
            newPlan.Sth = (uint32_t)sth;
        }
        else
        {
            /* The processing clock does not fit the symbol rate of the Manchester interface */
            retState = ADF_REQUEST_ERROR;
        }
    }
    else
    {
        /* The interface keeps the default value of the field */
    }

    if( ADF_REQUEST_OK == retState )
    {
        *plan = newPlan;
    }
    else
    {
        /* The plan is not valid, the output is not changed */
    }

    return ( retState );
}


/**
 * \brief Disables the serial interface and the clock generator (waits for the end of the disabling).
 *
 * \return ADF_REQUEST_OK when everything is disabled, ADF_REQUEST_ERROR when a wait timed out
 *         (the disabling of the remaining blocks is still done).
 */
static adf_RequestState_t AdfPriv_Stop_Serial( void )
{
    adf_RequestState_t retState = ADF_REQUEST_OK;
    adf_RequestState_t waitState = ADF_REQUEST_ERROR;
    adf_RequestState_t ckgState = ADF_REQUEST_ERROR;

    Adf_Reset_RegBit( ADF_REG_SITFCR, MDF_SITFCR_SITFEN );
    waitState = Adf_Reg_Wait_RegBitClr( ADF_REG_SITFCR, MDF_SITFCR_SITFACTIVE );

    if( ADF_REQUEST_ERROR == waitState )
    {
        retState = ADF_REQUEST_ERROR;
    }
    else
    {
        /* The interface is disabled */
    }

    Adf_Reset_RegBit( ADF_REG_CKGCR, ( MDF_CKGCR_CCK0EN | MDF_CKGCR_CCK1EN ) );
    Adf_Reset_RegBit( ADF_REG_CKGCR, MDF_CKGCR_CKGDEN );

    ckgState = Adf_Reg_Wait_RegBitClr( ADF_REG_CKGCR, MDF_CKGCR_CKGACTIVE );

    if( ADF_REQUEST_ERROR == ckgState )
    {
        retState = ADF_REQUEST_ERROR;
    }
    else
    {
        /* The clock generator is disabled */
    }

    return ( retState );
}


/**
 * \brief Disables the filter, the sound activity detector and the interrupts (waits for the end of the disabling).
 *
 * \return ADF_REQUEST_OK when everything is disabled, ADF_REQUEST_ERROR when a wait timed out
 *         (the disabling of the remaining blocks is still done).
 */
static adf_RequestState_t AdfPriv_Stop_Filter( void )
{
    adf_RequestState_t retState  = ADF_REQUEST_OK;
    adf_RequestState_t sadState  = ADF_REQUEST_ERROR;
    adf_RequestState_t fltState  = ADF_REQUEST_ERROR;

    Adf_Write_Reg( ADF_REG_DFLTIER, ADF_REG_BITS_CLEAR );
    Adf_Write_Reg( ADF_REG_DFLTCR, ADF_REG_BITS_CLEAR );

    fltState = Adf_Reg_Wait_RegBitClr( ADF_REG_DFLTCR, MDF_DFLTCR_DFLTACTIVE );
    sadState = AdfSad_Disable();

    Adf_Write_Reg( ADF_REG_DFLTISR, ADF_ISR_CLEAR_ALL );

    if( ( ADF_REQUEST_ERROR == fltState ) ||
        ( ADF_REQUEST_ERROR == sadState )    )
    {
        retState = ADF_REQUEST_ERROR;
    }
    else
    {
        /* The filter and the detector are disabled */
    }

    return ( retState );
}


/**
 * \brief Programs and enables the serial interface, verifies the result by read-back.
 *
 * \param sitfConfig [in] : Configuration of the interface.
 * \param sth        [in] : Value of the STH field.
 *
 * \return ADF_REQUEST_OK when the interface is enabled with the configuration, ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfPriv_Enable_Sitf( const adf_SitfConfig_t * const sitfConfig, uint32_t sth )
{
    const adf_RegMask_t  mask    = ( MDF_SITFCR_SITFMOD_Msk | MDF_SITFCR_SCKSRC_Msk | MDF_SITFCR_STH_Msk );
    const adf_RegValue_t value   = ( ( adf_SitfModeInfo[ sitfConfig->Mode ].Code  << MDF_SITFCR_SITFMOD_Pos ) |
                                     ( adf_SckSrcCode[ sitfConfig->ClockSource ]  << MDF_SITFCR_SCKSRC_Pos  ) |
                                     ( sth                                        << MDF_SITFCR_STH_Pos     )   );
    adf_RequestState_t   retState = ADF_REQUEST_ERROR;

    Adf_Set_RegVal( ADF_REG_SITFCR, mask, value );
    Adf_Set_RegBit( ADF_REG_SITFCR, MDF_SITFCR_SITFEN );
    retState = Adf_Reg_Wait_RegBitSet( ADF_REG_SITFCR, MDF_SITFCR_SITFACTIVE );

    if( ADF_REQUEST_OK == retState )
    {
        const adf_RegValue_t readBack = Adf_Get_RegVal( ADF_REG_SITFCR, mask );

        if( value == readBack )
        {
            retState = ADF_REQUEST_OK;
        }
        else
        {
            retState = ADF_REQUEST_ERROR;
        }
    }
    else
    {
        /* The interface did not become active */
    }

    return ( retState );
}


/**
 * \brief Programs the clock generator and the serial interface with a plan (the old state is
 *        stopped first), verifies the result by read-back.
 *
 * \param config [in] : Configuration of the module (valid).
 * \param plan   [in] : Plan calculated by AdfPriv_Plan_Clocks.
 *
 * \return ADF_REQUEST_OK when everything is programmed, ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfPriv_Apply_Plan( const adf_Config_t * const config,
                                              const adf_ClockPlan_t * const plan )
{
    adf_RequestState_t retState = AdfPriv_Stop_Serial();
    adf_RegMask_t      cckMask  = ( MDF_CKGCR_PROCDIV_Msk | MDF_CKGCR_CCKDIV_Msk  | MDF_CKGCR_CKGMOD_Msk |
                                    MDF_CKGCR_TRGSRC_Msk  | MDF_CKGCR_TRGSENS_Msk | MDF_CKGCR_CCK0DIR   |
                                    MDF_CKGCR_CCK1DIR                                                     );
    adf_RegValue_t     cckValue = ( ( ( plan->ProcDiv - 1u ) << MDF_CKGCR_PROCDIV_Pos ) |
                                    ( ( plan->CckDiv  - 1u ) << MDF_CKGCR_CCKDIV_Pos  )   );

    for( adf_CckId_t cckId = ADF_CCK_0; ADF_CCK_CNT > cckId; cckId++ )
    {
        if( ADF_CCK_OUTPUT == config->Clock.CckMode[ cckId ] )
        {
            cckValue |= adf_CckDirMask[ cckId ];
        }
        else
        {
            /* The common clock pin is an input */
        }
    }

    if( ADF_REQUEST_OK == retState )
    {
        Adf_Set_RegVal( ADF_REG_CKGCR, cckMask, cckValue );
        Adf_Set_RegBit( ADF_REG_CKGCR, MDF_CKGCR_CKGDEN );
        retState = Adf_Reg_Wait_RegBitSet( ADF_REG_CKGCR, MDF_CKGCR_CKGACTIVE );
    }
    else
    {
        /* The previous state could not be stopped */
    }

    if( ADF_REQUEST_OK == retState )
    {
        for( adf_CckId_t cckId = ADF_CCK_0; ADF_CCK_CNT > cckId; cckId++ )
        {
            if( ADF_FUNCTION_ACTIVE == plan->CckEnable[ cckId ] )
            {
                Adf_Set_RegBit( ADF_REG_CKGCR, adf_CckEnableMask[ cckId ] );
            }
            else
            {
                /* The interface does not use the clock output */
            }
        }

        const adf_RegValue_t readBack = Adf_Get_RegVal( ADF_REG_CKGCR, cckMask );

        if( cckValue != readBack )
        {
            retState = ADF_REQUEST_ERROR;
        }
        else
        {
            /* The clock generator is programmed as planned */
        }
    }
    else
    {
        /* The clock generator did not start */
    }

    if( ADF_REQUEST_OK == retState )
    {
        retState = AdfPriv_Enable_Sitf( &config->Sitf, plan->Sth );
    }
    else
    {
        /* A previous step failed */
    }

    return ( retState );
}


/**
 * \brief Checks that the processing clock is not faster than the bus clock of the peripheral.
 *
 * \param procClkHz [in] : Processing clock frequency.
 *
 * \return ADF_REQUEST_OK when the bus clock is at least the processing clock, ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfPriv_Check_BusClock( adf_Frequency_Hz_t procClkHz )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;
    rcc_FreqHz_t       busClk   = 0u;
    rcc_RequestState_t rccState = Rcc_Get_ClkBusClk( RCC_CLK_BUS_AHB1, &busClk );

    if( ( RCC_REQUEST_OK == rccState ) &&
        ( procClkHz      <= busClk   )    )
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
 * \brief Checks that the filter and the detector are stopped (the clock configuration needs it).
 *
 * \param data [in] : State of the module.
 *
 * \return ADF_REQUEST_OK when everything is stopped, ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfPriv_Check_AllStopped( const adf_ModuleData_t * const data )
{
    adf_RequestState_t retState     = ADF_REQUEST_OK;
    adf_FlagState_t    filterActive = ADF_FLAG_INACTIVE;
    adf_RequestState_t activeState  = AdfPriv_Get_FilterActive( &filterActive );

    if( ( ADF_REQUEST_ERROR   == activeState     ) ||
        ( ADF_FLAG_ACTIVE     == filterActive    ) ||
        ( ADF_FUNCTION_ACTIVE == data->SadActive )    )
    {
        retState = ADF_REQUEST_ERROR;
    }
    else
    {
        /* The filter and the detector are stopped */
    }

    return ( retState );
}


/**
 * \brief Applies a new clock / serial interface configuration to the initialized module.
 *
 * \param candidate [in] : New configuration of the module (only the clock and the serial interface are used).
 *
 * \return ADF_REQUEST_OK when the configuration was applied, ADF_REQUEST_ERROR otherwise (the old
 *         configuration is kept when the request is rejected before a register is written).
 */
static adf_RequestState_t AdfPriv_Reconfigure( const adf_Config_t * const candidate )
{
    adf_ModuleData_t * const data     = AdfPriv_Get_Data();
    adf_ClockPlan_t          plan     = { 0u };
    adf_RequestState_t       retState = AdfPriv_Check_Config( candidate );

    if( ADF_REQUEST_OK == retState )
    {
        retState = AdfPriv_Check_AllStopped( data );
    }
    else
    {
        /* The configuration is invalid */
    }

    if( ADF_REQUEST_OK == retState )
    {
        retState = AdfPriv_Plan_Clocks( candidate, data->KernelClkHz, &plan );
    }
    else
    {
        /* The filter or the detector is running, or the configuration is invalid */
    }

    if( ADF_REQUEST_OK == retState )
    {
        retState = AdfPriv_Check_BusClock( plan.ProcClkHz );
    }
    else
    {
        /* The clocks cannot be made */
    }

    if( ADF_REQUEST_OK == retState )
    {
        data->Config.Clock = candidate->Clock;
        data->Config.Sitf  = candidate->Sitf;

        retState        = AdfPriv_Apply_Plan( &data->Config, &plan );
        data->ProcClkHz = plan.ProcClkHz;
        data->CckClkHz  = plan.CckClkHz;

        /* The rate of the filter follows from the clocks: it has to be configured again */
        data->Configured = ADF_FUNCTION_INACTIVE;
    }
    else
    {
        /* The request is rejected, no register was written */
    }

    return ( retState );
}


/**
 * \brief Stops the hardware, releases the resources and clears the state of the module.
 *
 * \param kernelClkSource [in] : Kernel clock source that was enabled.
 *
 * \return ADF_REQUEST_OK when the hardware stopped in time, ADF_REQUEST_ERROR otherwise (the state is cleared anyway).
 */
static adf_RequestState_t AdfPriv_Teardown( adf_KernelClk_t kernelClkSource )
{
    adf_RequestState_t filterState = ADF_REQUEST_ERROR;
    adf_RequestState_t serialState = ADF_REQUEST_ERROR;
    adf_RequestState_t retState    = ADF_REQUEST_ERROR;
    rcc_RequestState_t rccState    = RCC_REQUEST_ERROR;

    AdfAcq_Deinit();

    filterState = AdfPriv_Stop_Filter();
    serialState = AdfPriv_Stop_Serial();
    rccState    = Rcc_Set_PeriphInactive( adf_KernelClkPeriph[ kernelClkSource ] );

    adf_Data = adf_EmptyData;

    if( ( ADF_REQUEST_OK == filterState ) &&
        ( ADF_REQUEST_OK == serialState ) &&
        ( RCC_REQUEST_OK == rccState    )    )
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
 * \brief Configures the pins of a configuration (the unused pin items are skipped).
 *
 * \param config [in] : Valid configuration of the module.
 *
 * \return ADF_REQUEST_OK when every used pin is configured, ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfPriv_Init_Pins( const adf_Config_t * const config )
{
    adf_RequestState_t retState = ADF_REQUEST_OK;

    if( ADF_SD_PIN_UNUSED != config->SdPin )
    {
        const adf_RequestState_t sdState = Adf_InitSdGpio( config->SdPin );

        if( ADF_REQUEST_ERROR == sdState )
        {
            retState = ADF_REQUEST_ERROR;
        }
        else
        {
            /* The serial data pin is configured */
        }
    }
    else
    {
        /* No serial data pin */
    }

    for( adf_CckId_t cckId = ADF_CCK_0; ADF_CCK_CNT > cckId; cckId++ )
    {
        if( ADF_CLOCK_PIN_UNUSED != config->CckPin[ cckId ] )
        {
            const adf_RequestState_t cckState = Adf_InitClockGpio( config->CckPin[ cckId ] );

            if( ADF_REQUEST_ERROR == cckState )
            {
                retState = ADF_REQUEST_ERROR;
            }
            else
            {
                /* The common clock pin is configured */
            }
        }
        else
        {
            /* No common clock pin */
        }
    }

    return ( retState );
}


/**
 * \brief Enables the clock, programs the hardware and the interrupt of the module (Adf_Init after the checks).
 *
 * \param config [in] : Valid configuration of the module.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR otherwise (the module is deinitialized).
 */
static adf_RequestState_t AdfPriv_Init_Hardware( const adf_Config_t * const config )
{
    adf_ModuleData_t * const data         = AdfPriv_Get_Data();
    const rcc_PeriphId_t     kernelPeriph = adf_KernelClkPeriph[ config->KernelClkSource ];
    rcc_FreqHz_t             kernelClk    = 0u;
    adf_ClockPlan_t          plan         = { 0u };
    adf_RequestState_t       retState     = ADF_REQUEST_ERROR;
    rcc_RequestState_t       rccState     = Rcc_Set_PeriphActive( kernelPeriph );

    if( RCC_REQUEST_OK == rccState )
    {
        rccState = Rcc_Get_PeriphClk( kernelPeriph, &kernelClk );
    }
    else
    {
        /* The kernel clock could not be enabled */
    }

    if( ( RCC_REQUEST_OK == rccState  ) &&
        ( 0u             <  kernelClk )    )
    {
        retState = AdfPriv_Plan_Clocks( config, kernelClk, &plan );
    }
    else
    {
        retState = ADF_REQUEST_ERROR;
    }

    if( ADF_REQUEST_OK == retState )
    {
        retState = AdfPriv_Check_BusClock( plan.ProcClkHz );
    }
    else
    {
        /* The kernel clock is not available or the clocks cannot be made */
    }

    if( ADF_REQUEST_OK == retState )
    {
        *data             = adf_EmptyData;
        data->Config      = *config;
        data->Sad         = config->Sad;
        data->KernelClkHz = kernelClk;
        data->ProcClkHz   = plan.ProcClkHz;
        data->CckClkHz    = plan.CckClkHz;

        retState = AdfPriv_Apply_Plan( &data->Config, &plan );
    }
    else
    {
        /* The bus clock is too slow */
    }

    if( ADF_REQUEST_OK == retState )
    {
        retState = AdfPriv_Init_Pins( config );
    }
    else
    {
        /* The hardware could not be programmed */
    }

    if( ADF_REQUEST_OK == retState )
    {
        retState = AdfAcq_Init();
    }
    else
    {
        /* A previous step failed */
    }

    if( ADF_REQUEST_OK == retState )
    {
        data->Initialized = ADF_FUNCTION_ACTIVE;
    }
    else
    {
        /* Init verifies its own result: the module is deinitialized and the error is returned */
        (void)AdfPriv_Teardown( config->KernelClkSource );
        retState = ADF_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Gets the gain step of a gain: the highest step whose gain is not above the requested one.
 *
 * \param gain [in] : Gain in the tenths of a decibel (not below the lowest step, see AdfPriv_Check_FilterConfig).
 *
 * \return Gain step.
 */
static adf_GainStep_t AdfPriv_Get_GainStep( adf_Gain_t gain )
{
    adf_GainStep_t step = 0u;

    for( adf_GainStep_t idx = 0u; ADF_GAIN_STEP_CNT > idx; idx++ )
    {
        if( adf_GainTenthDb[ idx ] <= gain )
        {
            step = idx;
        }
        else
        {
            /* The step is above the requested gain */
        }
    }

    return ( step );
}


/**
 * \brief Checks the configuration of the filter (nothing is written).
 *
 * \param config [in] : Configuration of the filter.
 *
 * \return ADF_REQUEST_OK for a valid configuration, ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfPriv_Check_FilterConfig( const adf_FilterConfig_t * const config )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

    if( ( ADF_INPUT_CNT          >  config->Input         ) &&
        ( ADF_CIC_CNT            >  config->CicOrder      ) &&
        ( ADF_HIGHPASS_CNT       >  config->HighPass      ) &&
        ( ADF_RESOLUTION_CNT     >  config->Resolution    ) &&
        ( ADF_ACQ_CNT            >  config->AcqMode       ) &&
        ( ADF_TRIGGER_CNT        >  config->TriggerSrc    ) &&
        ( ADF_TRIGGER_EDGE_CNT   >  config->TriggerEdge   ) &&
        ( ADF_FUNCTION_ACTIVE    >= config->Reshape       ) &&
        ( ADF_RATE_TOLERANCE_MAX >= config->RateTolerance ) &&
        ( 0u                     <  config->OutputRate    )    )
    {
        retState = ADF_REQUEST_OK;
    }
    else
    {
        retState = ADF_REQUEST_ERROR;
    }

    if( ( ADF_REQUEST_OK        == retState     ) &&
        ( ADF_GAIN_AUTO         != config->Gain ) &&
        ( adf_GainTenthDb[ 0u ] >  config->Gain )    )
    {
        /* A gain below the lowest step of the device */
        retState = ADF_REQUEST_ERROR;
    }
    else
    {
        /* The gain is automatic or it is a gain that the device has a step for */
    }

    return ( retState );
}


/**
 * \brief Gets the data rate of the input of the filter (the achieved bit clock of the serial interface).
 *
 * \param data [in] : State of the module.
 *
 * \return Data rate in Hz.
 */
static adf_Frequency_Hz_t AdfPriv_Get_InputRate( const adf_ModuleData_t * const data )
{
    const adf_SitfConfig_t * const sitf      = &data->Config.Sitf;
    adf_Frequency_Hz_t             inputRate = sitf->ClockHz;

    if( ( ADF_SITF_MANCHESTER >  sitf->Mode                                      ) &&
        ( ADF_CCK_OUTPUT      == data->Config.Clock.CckMode[ sitf->ClockSource ] )    )
    {
        /* The common clock output is generated by the module: the achieved frequency is the bit clock */
        inputRate = data->CckClkHz;
    }
    else
    {
        /* The bit clock is the one that was configured */
    }

    return ( inputRate );
}


/**
 * \brief Writes the filter registers of a configuration and verifies them by read-back.
 *
 * \param config     [in] : Valid configuration of the filter.
 * \param decimation [in] : Decimation ratio of the CIC filter.
 *
 * \return ADF_REQUEST_OK when the registers hold the configuration, ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfPriv_Apply_FilterConfig( const adf_FilterConfig_t * const config,
                                                      adf_Decimation_t decimation )
{
    adf_RequestState_t retState = ADF_REQUEST_OK;
    adf_ScaleCode_t    scale    = ADF_SCALE_CODE_MIN;
    adf_RegValue_t     cicValue = 0u;
    adf_RegValue_t     rsfValue = 0u;
    adf_RegValue_t     bsmxValue = ( (uint32_t)config->Input << MDF_BSMXCR_BSSEL_Pos );
    adf_RegMask_t      cicMask  = ( MDF_DFLTCICR_SCALE_Msk | MDF_DFLTCICR_MCICD_Msk |
                                    MDF_DFLTCICR_CICMOD_Msk | MDF_DFLTCICR_DATSRC_Msk );
    adf_RegMask_t      rsfMask  = ( MDF_DFLTRSFR_HPFC_Msk   | MDF_DFLTRSFR_HPFBYP_Msk |
                                    MDF_DFLTRSFR_RSFLTD_Msk | MDF_DFLTRSFR_RSFLTBYP_Msk );

    if( ADF_GAIN_AUTO == config->Gain )
    {
        scale = AdfPriv_Calc_GainCode( config->CicOrder, decimation, config->Reshape );
    }
    else
    {
        scale = AdfPriv_Get_ScaleCode( AdfPriv_Get_GainStep( config->Gain ) );
    }

    cicValue = ( ( scale                                  << MDF_DFLTCICR_SCALE_Pos  ) |
                 ( ( (uint32_t)decimation - 1u )          << MDF_DFLTCICR_MCICD_Pos  ) |
                 ( adf_CicModeCode[ config->CicOrder ]    << MDF_DFLTCICR_CICMOD_Pos ) |
                 ( ADF_DATSRC_BSMX                        << MDF_DFLTCICR_DATSRC_Pos )   );

    rsfValue = ( ( adf_HighPassCode[ config->HighPass ] << MDF_DFLTRSFR_HPFC_Pos    ) |
                 ( ADF_RSFLTD_BY_4                      << MDF_DFLTRSFR_RSFLTD_Pos  )   );

    if( ADF_HIGHPASS_OFF == config->HighPass )
    {
        rsfValue |= MDF_DFLTRSFR_HPFBYP;
    }
    else
    {
        /* The high-pass filter is used */
    }

    if( ADF_FUNCTION_INACTIVE == config->Reshape )
    {
        rsfValue |= MDF_DFLTRSFR_RSFLTBYP;
    }
    else
    {
        /* The reshape filter is used */
    }

    /* The bitstream matrix is locked while the filter is enabled: it is free here, the filter is stopped */
    retState = Adf_Reg_Wait_RegBitClr( ADF_REG_BSMXCR, MDF_BSMXCR_BSMXACTIVATE );

    if( ADF_REQUEST_OK == retState )
    {
        Adf_Set_RegVal( ADF_REG_BSMXCR, MDF_BSMXCR_BSSEL_Msk, bsmxValue );
        retState = Adf_Reg_Wait_RegVal( ADF_REG_BSMXCR, MDF_BSMXCR_BSSEL_Msk, bsmxValue );
    }
    else
    {
        /* The bitstream matrix stays active */
    }

    if( ADF_REQUEST_OK == retState )
    {
        Adf_Set_RegVal( ADF_REG_DFLTCICR, cicMask, cicValue );
        Adf_Set_RegVal( ADF_REG_DFLTRSFR, rsfMask, rsfValue );

        const adf_RequestState_t cicState = Adf_Reg_Wait_RegVal( ADF_REG_DFLTCICR, cicMask, cicValue );
        const adf_RequestState_t rsfState = Adf_Reg_Wait_RegVal( ADF_REG_DFLTRSFR, rsfMask, rsfValue );

        if( ( ADF_REQUEST_ERROR == cicState ) ||
            ( ADF_REQUEST_ERROR == rsfState )    )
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
        /* The bitstream could not be selected */
    }

    return ( retState );
}


/**
 * \brief Checks that the processing clock is fast enough for the reshape filter (it needs 24 processing clock
 *        periods for one sample).
 *
 * \param procClkHz  [in] : Processing clock frequency.
 * \param inputRate  [in] : Data rate of the input.
 * \param decimation [in] : Decimation ratio of the CIC filter.
 * \param reshape    [in] : The reshape filter is used.
 *
 * \return ADF_REQUEST_OK when the clock is fast enough (or the filter is bypassed), ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfPriv_Check_ReshapeClock( adf_Frequency_Hz_t procClkHz,
                                                      adf_Frequency_Hz_t inputRate,
                                                      adf_Decimation_t decimation,
                                                      adf_FunctionState_t reshape )
{
    adf_RequestState_t retState = ADF_REQUEST_OK;

    if( ADF_FUNCTION_ACTIVE == reshape )
    {
        const uint64_t available = (uint64_t)procClkHz * decimation;
        const uint64_t needed    = (uint64_t)ADF_RESHAPE_CYCLE_CNT * inputRate;

        if( available < needed )
        {
            /* The reshape filter would be overrun */
            retState = ADF_REQUEST_ERROR;
        }
        else
        {
            /* The processing clock is fast enough */
        }
    }
    else
    {
        /* The reshape filter is bypassed */
    }

    return ( retState );
}


/**
 * \brief Configures the filter (Adf_Set_FilterConfig after the parameter checks).
 *
 * \param data         [in/out] : State of the module.
 * \param filterConfig [in]     : Configuration of the filter.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR otherwise (nothing is written when the request is rejected).
 */
static adf_RequestState_t AdfPriv_Set_FilterConfig( adf_ModuleData_t * const data,
                                                    const adf_FilterConfig_t * const filterConfig )
{
    adf_FlagState_t    filterActive = ADF_FLAG_INACTIVE;
    adf_Frequency_Hz_t inputRate    = 0u;
    adf_Decimation_t   decimation   = 0u;
    adf_RequestState_t activeState  = ADF_REQUEST_ERROR;
    adf_RequestState_t retState     = AdfPriv_Check_FilterConfig( filterConfig );

    if( ADF_REQUEST_OK == retState )
    {
        activeState = AdfPriv_Get_FilterActive( &filterActive );

        if( ( ADF_REQUEST_ERROR == activeState  ) ||
            ( ADF_FLAG_ACTIVE   == filterActive )    )
        {
            /* The configuration of a running filter is not changed */
            retState = ADF_REQUEST_ERROR;
        }
        else
        {
            /* The filter is stopped */
        }
    }
    else
    {
        /* The configuration is invalid */
    }

    if( ADF_REQUEST_OK == retState )
    {
        inputRate = AdfPriv_Get_InputRate( data );
        retState  = AdfPriv_Calc_Decimation( inputRate,
                                             filterConfig->OutputRate,
                                             filterConfig->RateTolerance,
                                             filterConfig->CicOrder,
                                             filterConfig->Reshape,
                                             &decimation );
    }
    else
    {
        /* The filter is running or the configuration is invalid */
    }

    if( ADF_REQUEST_OK == retState )
    {
        retState = AdfPriv_Check_ReshapeClock( data->ProcClkHz, inputRate, decimation, filterConfig->Reshape );
    }
    else
    {
        /* No decimation ratio within the tolerance */
    }

    if( ADF_REQUEST_OK == retState )
    {
        data->Configured = ADF_FUNCTION_INACTIVE;
        retState = AdfPriv_Apply_FilterConfig( filterConfig, decimation );
    }
    else
    {
        /* The request is rejected, no register was written */
    }

    if( ADF_REQUEST_OK == retState )
    {
        data->Filter        = *filterConfig;
        data->CicDecimation = decimation;
        data->OutputRate    = AdfPriv_Calc_OutputRate( inputRate, decimation, filterConfig->Reshape );
        data->Configured    = ADF_FUNCTION_ACTIVE;
    }
    else
    {
        /* The filter keeps its previous state */
    }

    return ( retState );
}

#endif /* ADF1 */

/* ========================= EXPORTED FUNCTIONS =============================== */

#if defined(ADF1)

/**
 * \brief Gets the state of the module (shared with Adf_Acq.c, Adf_Sad.c and the unit tests).
 *
 * \return Pointer to the state of the module.
 */
adf_ModuleData_t * AdfPriv_Get_Data( void )
{
    return ( &adf_Data );
}


/**
 * \brief Gets the active flag of the digital filter (the filter is running or waits for its trigger).
 *
 * \param filterActive [out] : Active flag of the filter.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR for a null pointer.
 */
adf_RequestState_t AdfPriv_Get_FilterActive( adf_FlagState_t * const filterActive )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

    if( ADF_NULL_PTR != filterActive )
    {
        const adf_RegValue_t activeBit = Adf_Get_RegBit( ADF_REG_DFLTCR, MDF_DFLTCR_DFLTACTIVE );

        if( ADF_REG_BITS_CLEAR != activeBit )
        {
            *filterActive = ADF_FLAG_ACTIVE;
        }
        else
        {
            *filterActive = ADF_FLAG_INACTIVE;
        }

        retState = ADF_REQUEST_OK;
    }
    else
    {
        retState = ADF_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Calculates the dividers of the clock generator.
 *
 * Without a common clock output the processing clock divider is the highest that keeps the processing
 * clock at least procClkMinHz. With a common clock output the common clock divider (the ratio of the
 * processing clock to the common clock) is searched from cckDivMin to the highest value for the
 * combination whose common clock is the nearest to cckClkHz (the lowest ratio wins a tie); the result
 * is accepted within ADF_CLOCK_TOLERANCE_PERMILLE.
 *
 * \param kernelClkHz  [in]  : Kernel clock frequency.
 * \param procClkMinHz [in]  : Lowest processing clock frequency.
 * \param cckClkHz     [in]  : Wanted common clock frequency, 0 when no common clock is generated.
 * \param cckDivMin    [in]  : Lowest ratio of the processing clock to the common clock (1 .. 16).
 * \param procDiv      [out] : Processing clock divider (1 .. 128, the PROCDIV field value plus one).
 * \param cckDiv       [out] : Common clock divider (1 .. 16, the CCKDIV field value plus one).
 *
 * \return ADF_REQUEST_OK when the dividers exist, ADF_REQUEST_ERROR otherwise (the outputs are not changed).
 */
adf_RequestState_t AdfPriv_Calc_ClockDividers( adf_Frequency_Hz_t kernelClkHz,
                                               adf_Frequency_Hz_t procClkMinHz,
                                               adf_Frequency_Hz_t cckClkHz,
                                               adf_ClockDiv_t cckDivMin,
                                               adf_ClockDiv_t * const procDiv,
                                               adf_ClockDiv_t * const cckDiv )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

    if( ( ADF_NULL_PTR != procDiv      ) &&
        ( ADF_NULL_PTR != cckDiv       ) &&
        ( 0u           <  kernelClkHz  ) &&
        ( 0u           <  procClkMinHz )    )
    {
        if( 0u == cckClkHz )
        {
            const adf_ClockDiv_t divider = ( kernelClkHz / procClkMinHz );

            if( 0u < divider )
            {
                if( ADF_PROC_DIV_MAX < divider )
                {
                    *procDiv = ADF_PROC_DIV_MAX;
                }
                else
                {
                    *procDiv = divider;
                }

                *cckDiv  = 1u;
                retState = ADF_REQUEST_OK;
            }
            else
            {
                /* The kernel clock is slower than the processing clock that is needed */
                retState = ADF_REQUEST_ERROR;
            }
        }
        else
        {
            adf_ClockDiv_t bestProc = 0u;
            adf_ClockDiv_t bestCck  = 0u;
            uint32_t       bestErr  = UINT32_MAX;
            adf_ClockDiv_t start    = cckDivMin;

            if( 0u == start )
            {
                start = 1u;
            }
            else
            {
                /* The lowest ratio was given */
            }

            for( adf_ClockDiv_t ratio = start; ADF_CCK_DIV_MAX >= ratio; ratio++ )
            {
                const uint64_t target  = (uint64_t)cckClkHz * ratio;
                uint64_t       divCand = ( (uint64_t)kernelClkHz + ( target / ADF_ROUND_DIVISOR ) ) / target;

                if( 0u == divCand )
                {
                    divCand = 1u;
                }
                else
                {
                    /* The divider is at least one */
                }

                if( (uint64_t)ADF_PROC_DIV_MAX >= divCand )
                {
                    const uint64_t proc = (uint64_t)kernelClkHz / divCand;

                    if( (uint64_t)procClkMinHz <= proc )
                    {
                        const uint64_t cck  = proc / ratio;
                        uint64_t       diff = 0u;

                        if( cck > cckClkHz )
                        {
                            diff = cck - cckClkHz;
                        }
                        else
                        {
                            diff = (uint64_t)cckClkHz - cck;
                        }

                        const uint32_t err = (uint32_t)( ( diff * ADF_PERMILLE_DENOMINATOR ) / cckClkHz );

                        if( bestErr > err )
                        {
                            bestErr  = err;
                            bestProc = (adf_ClockDiv_t)divCand;
                            bestCck  = ratio;
                        }
                        else
                        {
                            /* The earlier ratio is at least as near */
                        }
                    }
                    else
                    {
                        /* The processing clock would be below the lowest one */
                    }
                }
                else
                {
                    /* The processing clock divider does not exist */
                }
            }

            if( ( 0u                           <  bestProc ) &&
                ( ADF_CLOCK_TOLERANCE_PERMILLE >= bestErr  )    )
            {
                *procDiv = bestProc;
                *cckDiv  = bestCck;
                retState = ADF_REQUEST_OK;
            }
            else
            {
                /* No combination within the tolerance */
                retState = ADF_REQUEST_ERROR;
            }
        }
    }
    else
    {
        retState = ADF_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Calculates the output rate of the filter for a decimation ratio of the CIC filter.
 *
 * \param inputRate  [in] : Data rate of the input (Hz).
 * \param decimation [in] : Decimation ratio of the CIC filter.
 * \param reshape    [in] : The reshape filter (decimation by four) is used.
 *
 * \return Output rate in Hz (rounded to the nearest), 0 for a zero decimation.
 */
adf_Frequency_Hz_t AdfPriv_Calc_OutputRate( adf_Frequency_Hz_t inputRate,
                                            adf_Decimation_t decimation,
                                            adf_FunctionState_t reshape )
{
    adf_Frequency_Hz_t outputRate = 0u;
    uint64_t           total      = decimation;

    if( ADF_FUNCTION_ACTIVE == reshape )
    {
        total *= ADF_RESHAPE_DECIMATION;
    }
    else
    {
        /* The reshape filter is bypassed, the total decimation is the CIC one */
    }

    if( 0u < total )
    {
        outputRate = (adf_Frequency_Hz_t)( ( (uint64_t)inputRate + ( total / ADF_ROUND_DIVISOR ) ) / total );
    }
    else
    {
        outputRate = 0u;
    }

    return ( outputRate );
}


/**
 * \brief Searches the decimation ratio of the CIC filter for a requested output rate.
 *
 * The ratio is the one nearest to inputRate / ( outputRate x decimation of the reshape filter ); it is
 * accepted when it is within the limits of the CIC order and when the achieved rate differs from the
 * requested one by at most the tolerance.
 *
 * \param inputRate  [in]  : Data rate of the input (Hz).
 * \param outputRate [in]  : Requested output rate (Hz).
 * \param tolerance  [in]  : Accepted difference of the achieved rate (thousandths).
 * \param cicOrder   [in]  : Order of the CIC filter.
 * \param reshape    [in]  : The reshape filter (decimation by four) is used.
 * \param decimation [out] : Decimation ratio of the CIC filter.
 *
 * \return ADF_REQUEST_OK when a ratio within the tolerance exists, ADF_REQUEST_ERROR otherwise (output unchanged).
 */
adf_RequestState_t AdfPriv_Calc_Decimation( adf_Frequency_Hz_t inputRate,
                                            adf_Frequency_Hz_t outputRate,
                                            adf_Permille_t tolerance,
                                            adf_CicOrder_t cicOrder,
                                            adf_FunctionState_t reshape,
                                            adf_Decimation_t * const decimation )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

    if( ( ADF_NULL_PTR           != decimation ) &&
        ( 0u                     <  inputRate  ) &&
        ( 0u                     <  outputRate ) &&
        ( ADF_CIC_CNT            >  cicOrder   ) &&
        ( ADF_RATE_TOLERANCE_MAX >= tolerance  )    )
    {
        uint64_t shapeRatio = 1u;
        uint64_t denom      = 0u;
        uint64_t ratio      = 0u;

        if( ADF_FUNCTION_ACTIVE == reshape )
        {
            shapeRatio = ADF_RESHAPE_DECIMATION;
        }
        else
        {
            /* The reshape filter is bypassed */
        }

        denom = (uint64_t)outputRate * shapeRatio;
        ratio = ( (uint64_t)inputRate + ( denom / ADF_ROUND_DIVISOR ) ) / denom;

        if( ( (uint64_t)ADF_CIC_DECIMATION_MIN           <= ratio ) &&
            ( (uint64_t)adf_CicDecimationMax[ cicOrder ] >= ratio )    )
        {
            const adf_Decimation_t   candidate = (adf_Decimation_t)ratio;
            const adf_Frequency_Hz_t achieved  = AdfPriv_Calc_OutputRate( inputRate, candidate, reshape );
            uint64_t                 diff      = 0u;

            if( achieved > outputRate )
            {
                diff = (uint64_t)achieved - outputRate;
            }
            else
            {
                diff = (uint64_t)outputRate - achieved;
            }

            if( ( diff * ADF_PERMILLE_DENOMINATOR ) <= ( (uint64_t)tolerance * outputRate ) )
            {
                *decimation = candidate;
                retState    = ADF_REQUEST_OK;
            }
            else
            {
                /* The nearest ratio is not within the tolerance */
                retState = ADF_REQUEST_ERROR;
            }
        }
        else
        {
            /* The ratio is out of the limits of the CIC filter */
            retState = ADF_REQUEST_ERROR;
        }
    }
    else
    {
        retState = ADF_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Gets the SCALE field value of a gain step.
 *
 * \param step [in] : Gain step, 0 (lowest gain) .. ADF_GAIN_STEP_CNT - 1.
 *
 * \return Value of the SCALE field.
 */
adf_ScaleCode_t AdfPriv_Get_ScaleCode( adf_GainStep_t step )
{
    adf_ScaleCode_t scaleCode = 0u;

    if( ADF_GAIN_STEP_ZERO <= step )
    {
        scaleCode = step - ADF_GAIN_STEP_ZERO;
    }
    else
    {
        scaleCode = step + ADF_SCALE_CODE_NEG_OFFSET;
    }

    return ( scaleCode );
}


/**
 * \brief Calculates the SCALE field value of the highest gain that keeps a full-scale input without a saturation.
 *
 * The CIC output of a full-scale input is the decimation ratio to the power of the CIC order (the serial
 * bitstream is plus / minus one). It has to stay below the range of the gain stage: 24 bits, or 22 bits
 * when the reshape filter follows (RM0517 gain adjustment policy).
 *
 * \param cicOrder   [in] : Order of the CIC filter.
 * \param decimation [in] : Decimation ratio of the CIC filter.
 * \param reshape    [in] : The reshape filter is used.
 *
 * \return Value of the SCALE field (the lowest gain when even that saturates).
 */
adf_ScaleCode_t AdfPriv_Calc_GainCode( adf_CicOrder_t cicOrder,
                                       adf_Decimation_t decimation,
                                       adf_FunctionState_t reshape )
{
    uint64_t        fullScale = 1u;
    uint32_t        dataBits  = ADF_DATA_BITS_PLAIN;
    uint32_t        exponent  = 1u;
    uint32_t        foundStep = 0u;
    adf_FlagState_t found     = ADF_FLAG_INACTIVE;

    if( ADF_CIC_CNT > cicOrder )
    {
        exponent = adf_CicOrderExponent[ cicOrder ];
    }
    else
    {
        /* Unknown order: the gain of a first order filter */
        exponent = 1u;
    }

    for( uint32_t idx = 0u; exponent > idx; idx++ )
    {
        fullScale *= decimation;
    }

    if( ADF_FUNCTION_ACTIVE == reshape )
    {
        dataBits = ADF_DATA_BITS_RESHAPE;
    }
    else
    {
        /* The data range without the reshape filter */
    }

    if( ADF_GAIN_FULLSCALE_MAX > fullScale )
    {
        const uint64_t limit = ( (uint64_t)1u << ( dataBits + ADF_GAIN_HEADROOM_SHIFT ) );

        for( uint32_t stepIdx = 0u;
             ( ADF_GAIN_STEP_CNT  > stepIdx ) &&
             ( ADF_FLAG_INACTIVE == found   );
             stepIdx++ )
        {
            /* Searched from the highest gain step */
            const uint32_t candidate  = ( ( ADF_GAIN_STEP_CNT - 1u ) - stepIdx );
            const uint32_t shift      = ( candidate / ADF_GAIN_STEPS_PER_BIT );
            uint64_t       multiplier = ADF_GAIN_MUL_EVEN;

            if( 0u != ( candidate % ADF_GAIN_STEPS_PER_BIT ) )
            {
                multiplier = ADF_GAIN_MUL_ODD;
            }
            else
            {
                /* An even step is a power of two */
            }

            if( limit > ( ( fullScale * multiplier ) << shift ) )
            {
                foundStep = candidate;
                found     = ADF_FLAG_ACTIVE;
            }
            else
            {
                /* The gain saturates a full-scale input */
            }
        }
    }
    else
    {
        /* The CIC output exceeds the range even without a gain: the lowest gain */
        foundStep = 0u;
    }

    return ( AdfPriv_Get_ScaleCode( foundStep ) );
}

#endif /* ADF1 */

/* ========================= EXPORTED FUNCTIONS =============================== */

/**
 * \brief Gets the module version.
 *
 * \return Version of the module.
 */
adf_ModuleVersion_t Adf_Get_ModuleVersion( void )
{
    adf_ModuleVersion_t version;

    version.Major = ADF_VERSION_MAJOR;
    version.Minor = ADF_VERSION_MINOR;
    version.Patch = ADF_VERSION_PATCH;

    return ( version );
}


/**
 * \brief Fills the default configuration: the PDM interface of 2.048 MHz on the common clock 0 output, the PLL1
 *        output Q as the kernel clock, the samples are read by Adf_Task, the detector learns the noise for
 *        32 frames of 512 samples (one second at 16 kHz) and then detects a sound 12 dB above it, no pin and no
 *        callback.
 *
 * \param adfConfig [out] : Pointer to the configuration to fill.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR for a null pointer or on a line without the ADF peripheral.
 */
adf_RequestState_t Adf_Get_DefaultConfig( adf_Config_t * const adfConfig )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    if( ADF_NULL_PTR != adfConfig )
    {
        adfConfig->KernelClkSource        = ADF_KERNEL_CLK_PLL1Q;
        adfConfig->Clock.MinProcClockHz   = 0u;
        adfConfig->Sitf.Mode              = ADF_SITF_PDM;
        adfConfig->Sitf.ClockSource       = ADF_SITF_CLOCK_CCK0;
        adfConfig->Sitf.ClockHz           = ADF_BIT_CLOCK_DEFAULT_HZ;
        adfConfig->Sad.Mode               = ADF_SAD_MODE_VOICE;
        adfConfig->Sad.FrameSize          = ADF_SAD_FRAME_512;
        adfConfig->Sad.Hysteresis         = ADF_FUNCTION_ACTIVE;
        adfConfig->Sad.Threshold          = ADF_SAD_THRESHOLD_12_0_DB;
        adfConfig->Sad.NoiseMin           = ADF_SAD_NOISE_MIN_DEFAULT;
        adfConfig->Sad.LearnFrames        = ADF_SAD_LEARN_32;
        adfConfig->Sad.NoiseSlope         = ADF_SAD_SLOPE_DEFAULT;
        adfConfig->Sad.Hangover           = ADF_SAD_HANGOVER_8;
        adfConfig->Sad.EventOnExit        = ADF_FUNCTION_INACTIVE;
        adfConfig->Sad.Capture            = ADF_SAD_CAPTURE_NONE;
        adfConfig->XferMode               = ADF_XFER_MODE_POLL;
        adfConfig->Dma.PeriphId           = GPDMA_PERIPH_1;
        adfConfig->Dma.ChannelId          = GPDMA_CHANNEL_0;
        adfConfig->Dma.Priority           = GPDMA_PRIORITY_LOW;
        adfConfig->SdPin                  = ADF_SD_PIN_UNUSED;
        adfConfig->IrqPriority            = ADF_IRQ_PRIORITY_DEFAULT;
        adfConfig->StreamHalfCallback     = ADF_NULL_PTR;
        adfConfig->StreamCompleteCallback = ADF_NULL_PTR;
        adfConfig->SadCallback            = ADF_NULL_PTR;
        adfConfig->ErrorCallback          = ADF_NULL_PTR;

        for( adf_CckId_t cckId = ADF_CCK_0; ADF_CCK_CNT > cckId; cckId++ )
        {
            adfConfig->Clock.CckMode[ cckId ] = ADF_CCK_OUTPUT;
            adfConfig->CckPin[ cckId ]        = ADF_CLOCK_PIN_UNUSED;
        }

        retState = ADF_REQUEST_OK;
    }
    else
    {
        /* Null pointer, nothing to fill */
        retState = ADF_REQUEST_ERROR;
    }
#else
    (void)adfConfig;
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Initializes the module: enables the kernel clock, programs the clock generator and the serial interface,
 *        configures the pins and the interrupt. The filter and the detector are left stopped. The result is
 *        verified by read-back; on a failure the module is deinitialized and an error is returned.
 *
 * \param adfConfig [in] : Pointer to the configuration of the module.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR for an invalid or an unrealizable configuration, an
 *         initialized module, or on a line without the ADF peripheral.
 */
adf_RequestState_t Adf_Init( const adf_Config_t * const adfConfig )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_NULL_PTR          != adfConfig         ) &&
        ( ADF_FUNCTION_INACTIVE == data->Initialized )    )
    {
        retState = AdfPriv_Check_Config( adfConfig );
    }
    else
    {
        /* Null pointer or the module is initialized already */
        retState = ADF_REQUEST_ERROR;
    }

    if( ADF_REQUEST_OK == retState )
    {
        retState = AdfPriv_Init_Hardware( adfConfig );
    }
    else
    {
        /* The configuration is rejected before any access */
    }
#else
    (void)adfConfig;
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Deinitializes the module: stops the filter, the detector and the interface, releases the DMA channel and
 *        the interrupt and disables the kernel clock.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR when the module is not initialized, when a part of the
 *         hardware did not stop in time (the state is cleared anyway), or on a line without the ADF peripheral.
 */
adf_RequestState_t Adf_Deinit( void )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ADF_FUNCTION_ACTIVE == data->Initialized )
    {
        retState = AdfPriv_Teardown( data->Config.KernelClkSource );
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
 * \brief Sets the configuration of the serial interface (the clock generator is programmed again, the filter and the
 *        detector have to be stopped and the filter has to be configured again afterwards).
 *
 * \param sitfConfig [in] : Pointer to the configuration of the interface.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR otherwise (nothing is written when the request is rejected).
 */
adf_RequestState_t Adf_Set_SitfConfig( const adf_SitfConfig_t * const sitfConfig )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_NULL_PTR        != sitfConfig        ) &&
        ( ADF_FUNCTION_ACTIVE == data->Initialized )    )
    {
        adf_Config_t candidate = data->Config;

        candidate.Sitf = *sitfConfig;
        retState = AdfPriv_Reconfigure( &candidate );
    }
    else
    {
        /* Null pointer or the module is not initialized */
        retState = ADF_REQUEST_ERROR;
    }
#else
    (void)sitfConfig;
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Sets the configuration of the clocks (the clock generator is programmed again, the filter and the detector
 *        have to be stopped and the filter has to be configured again afterwards).
 *
 * \param clockConfig [in] : Pointer to the configuration of the clocks.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR otherwise (nothing is written when the request is rejected).
 */
adf_RequestState_t Adf_Set_ClockConfig( const adf_ClockConfig_t * const clockConfig )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_NULL_PTR        != clockConfig       ) &&
        ( ADF_FUNCTION_ACTIVE == data->Initialized )    )
    {
        adf_Config_t candidate = data->Config;

        candidate.Clock = *clockConfig;
        retState = AdfPriv_Reconfigure( &candidate );
    }
    else
    {
        /* Null pointer or the module is not initialized */
        retState = ADF_REQUEST_ERROR;
    }
#else
    (void)clockConfig;
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Sets the configuration of the filter: searches the decimation ratio of the CIC filter for the output rate,
 *        checks the processing clock for the reshape filter, selects the gain and writes the registers. The filter
 *        has to be stopped. The achieved rate is returned by Adf_Get_OutputRate.
 *
 * \param filterConfig [in] : Pointer to the configuration of the filter.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR otherwise (nothing is written when the request is rejected).
 */
adf_RequestState_t Adf_Set_FilterConfig( const adf_FilterConfig_t * const filterConfig )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_NULL_PTR        != filterConfig      ) &&
        ( ADF_FUNCTION_ACTIVE == data->Initialized )    )
    {
        retState = AdfPriv_Set_FilterConfig( data, filterConfig );
    }
    else
    {
        /* Null pointer or the module is not initialized */
        retState = ADF_REQUEST_ERROR;
    }
#else
    (void)filterConfig;
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Gets the output rate that the configuration of the filter achieves.
 *
 * \param outputRate [out] : Pointer that receives the achieved output rate (Hz).
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR when the filter was not configured or for a null pointer.
 */
adf_RequestState_t Adf_Get_OutputRate( adf_Frequency_Hz_t * const outputRate )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_NULL_PTR        != outputRate        ) &&
        ( ADF_FUNCTION_ACTIVE == data->Initialized ) &&
        ( ADF_FUNCTION_ACTIVE == data->Configured  )    )
    {
        *outputRate = data->OutputRate;
        retState    = ADF_REQUEST_OK;
    }
    else
    {
        /* Null pointer, the module is not initialized or the filter was not configured */
        retState = ADF_REQUEST_ERROR;
    }
#else
    (void)outputRate;
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Sets the gain of the filter (the nearest lower step of the device, or the highest gain without a saturation
 *        of a full-scale input for ADF_GAIN_AUTO). The gain can be changed while the filter is running (the samples
 *        are disturbed during the change).
 *
 * \param gain [in] : Gain in the tenths of a decibel, or \ref ADF_GAIN_AUTO.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR when the filter was not configured, the gain is below the
 *         lowest step, or the gain was not applied in time.
 */
adf_RequestState_t Adf_Set_Gain( adf_Gain_t gain )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_FUNCTION_ACTIVE     == data->Initialized ) &&
        ( ADF_FUNCTION_ACTIVE     == data->Configured  ) &&
        ( ( ADF_GAIN_AUTO         == gain         ) ||
          ( adf_GainTenthDb[ 0u ] <= gain         )    )    )
    {
        adf_ScaleCode_t scale = ADF_SCALE_CODE_MIN;

        if( ADF_GAIN_AUTO == gain )
        {
            scale = AdfPriv_Calc_GainCode( data->Filter.CicOrder, data->CicDecimation, data->Filter.Reshape );
        }
        else
        {
            scale = AdfPriv_Get_ScaleCode( AdfPriv_Get_GainStep( gain ) );
        }

        Adf_Set_RegVal( ADF_REG_DFLTCICR, MDF_DFLTCICR_SCALE_Msk, ( scale << MDF_DFLTCICR_SCALE_Pos ) );
        retState = Adf_Reg_Wait_RegVal( ADF_REG_DFLTCICR, MDF_DFLTCICR_SCALE_Msk, ( scale << MDF_DFLTCICR_SCALE_Pos ) );

        if( ADF_REQUEST_OK == retState )
        {
            data->Filter.Gain = gain;
        }
        else
        {
            /* The new gain was ignored by the filter */
        }
    }
    else
    {
        /* The module is not initialized, the filter was not configured or the gain is not available */
        retState = ADF_REQUEST_ERROR;
    }
#else
    (void)gain;
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Configures the serial data pin (ADF_SDI0) as the alternate function of the ADF.
 *
 * \param sdPin [in] : Pin item.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR for the unused item, a pin of another signal, or when the
 *         Gpio module rejects the configuration.
 */
adf_RequestState_t Adf_InitSdGpio( adf_SdPin_t sdPin )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    const uint32_t kind  = ADF_BIT_MASK_DECODE_KIND( sdPin );
    const uint32_t index = ADF_BIT_MASK_DECODE_INDEX( sdPin );

    if( ( ADF_SD_PIN_UNUSED != sdPin ) &&
        ( ADF_PIN_KIND_SD   == kind  ) &&
        ( 0u                == index )    )
    {
        retState = AdfPriv_InitAltFuncGpio( (gpio_PortId_t)ADF_BIT_MASK_DECODE_PORT( sdPin ),
                                            (gpio_PinId_t)ADF_BIT_MASK_DECODE_PIN( sdPin ),
                                            (gpio_AltFunction_t)ADF_BIT_MASK_DECODE_AF( sdPin ),
                                            GPIO_PIN_PULL_NONE );
    }
    else
    {
        /* Unused item or a pin of another signal */
        retState = ADF_REQUEST_ERROR;
    }
#else
    (void)sdPin;
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Configures a common clock pin (ADF_CCK0 or ADF_CCK1) as the alternate function of the ADF.
 *
 * \param clockPin [in] : Pin item.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR for the unused item, a pin of another signal, or when the
 *         Gpio module rejects the configuration.
 */
adf_RequestState_t Adf_InitClockGpio( adf_ClockPin_t clockPin )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    const uint32_t kind  = ADF_BIT_MASK_DECODE_KIND( clockPin );
    const uint32_t index = ADF_BIT_MASK_DECODE_INDEX( clockPin );

    if( ( ADF_CLOCK_PIN_UNUSED != clockPin ) &&
        ( ADF_PIN_KIND_CCK     == kind     ) &&
        ( ADF_CCK_CNT          >  index    )    )
    {
        retState = AdfPriv_InitAltFuncGpio( (gpio_PortId_t)ADF_BIT_MASK_DECODE_PORT( clockPin ),
                                            (gpio_PinId_t)ADF_BIT_MASK_DECODE_PIN( clockPin ),
                                            (gpio_AltFunction_t)ADF_BIT_MASK_DECODE_AF( clockPin ),
                                            GPIO_PIN_PULL_NONE );
    }
    else
    {
        /* Unused item or a pin of another signal */
        retState = ADF_REQUEST_ERROR;
    }
#else
    (void)clockPin;
#endif /* ADF1 */

    return ( retState );
}
