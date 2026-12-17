/**
 * \author Mr.Nobody
 * \file Adf_Pins.h
 * \ingroup Adf
 * \brief Adf module pin enumerations (generated)
 *
 * Generated from the STM32CubeMX database by a script, do not edit by hand. The ADF peripheral
 * exists on STM32H5E4 / H5E5 / H5F4 / H5F5 only, the lists of the other lines hold the unused item.
 * Every item is one valid (signal, port, pin, alternate function) combination, the value is
 * packed by the encode macros of Adf_Types.h (the signal index, the port, the pin and the
 * alternate function).
 *
 */

#ifndef ADF_ADF_PINS_H
#define ADF_ADF_PINS_H
/* ============================== INCLUDES ================================== */
#include "Gpio_Port.h"                      /* GPIO Port module definitions   */
/* ============================== TYPEDEFS ================================== */

/**
 * \brief List of the serial data input pins (ADF_SDI0) of the ADF instance
 *        (STM32CubeMX database, a pin that exists only on some lines is guarded by the CMSIS
 *        device line, the ADF peripheral exists on STM32H5E4 / H5E5 / H5F4 / H5F5 only)
 */
typedef enum
{
#if defined(ADF1)
    ADF_SD_PIN_0_PB2  = ADF_SD_ENCODE( 0u, GPIO_PORT_B, GPIO_PIN_ID_2 , GPIO_ALT_FUNC_1 ), /**< SDI0 PB2 */
    ADF_SD_PIN_0_PC1  = ADF_SD_ENCODE( 0u, GPIO_PORT_C, GPIO_PIN_ID_1 , GPIO_ALT_FUNC_1 ), /**< SDI0 PC1 */
    ADF_SD_PIN_0_PD6  = ADF_SD_ENCODE( 0u, GPIO_PORT_D, GPIO_PIN_ID_6 , GPIO_ALT_FUNC_1 ), /**< SDI0 PD6 */
    ADF_SD_PIN_0_PE4  = ADF_SD_ENCODE( 0u, GPIO_PORT_E, GPIO_PIN_ID_4 , GPIO_ALT_FUNC_3 ), /**< SDI0 PE4 */
    ADF_SD_PIN_0_PE6  = ADF_SD_ENCODE( 0u, GPIO_PORT_E, GPIO_PIN_ID_6 , GPIO_ALT_FUNC_3 ), /**< SDI0 PE6 */
    ADF_SD_PIN_0_PF15 = ADF_SD_ENCODE( 0u, GPIO_PORT_F, GPIO_PIN_ID_15, GPIO_ALT_FUNC_1 ), /**< SDI0 PF15 */
#endif
#if defined(STM32H5E5xx) || \
    defined(STM32H5F5xx)
    ADF_SD_PIN_0_PJ7  = ADF_SD_ENCODE( 0u, GPIO_PORT_J, GPIO_PIN_ID_7 , GPIO_ALT_FUNC_3 ), /**< SDI0 PJ7 */
#endif
    ADF_SD_PIN_UNUSED = ADF_PIN_CODE_UNUSED, /**< No pin assigned */
}   adf_SdPin_t;


/**
 * \brief List of the common clock pins of the ADF instance: the clock input / outputs ADF_CCK0 and
 *        ADF_CCK1 (STM32CubeMX database, a pin that exists only on some lines is guarded by the
 *        CMSIS device line)
 */
typedef enum
{
#if defined(ADF1)
    ADF_CCK_PIN_0_PC4    = ADF_CCK_ENCODE( 0u, GPIO_PORT_C, GPIO_PIN_ID_4 , GPIO_ALT_FUNC_4 ), /**< CCK0 PC4 */
    ADF_CCK_PIN_0_PD11   = ADF_CCK_ENCODE( 0u, GPIO_PORT_D, GPIO_PIN_ID_11, GPIO_ALT_FUNC_1 ), /**< CCK0 PD11 */
    ADF_CCK_PIN_0_PE2    = ADF_CCK_ENCODE( 0u, GPIO_PORT_E, GPIO_PIN_ID_2 , GPIO_ALT_FUNC_3 ), /**< CCK0 PE2 */
    ADF_CCK_PIN_0_PF13   = ADF_CCK_ENCODE( 0u, GPIO_PORT_F, GPIO_PIN_ID_13, GPIO_ALT_FUNC_1 ), /**< CCK0 PF13 */
#endif
#if defined(STM32H5E5xx) || \
    defined(STM32H5F5xx)
    ADF_CCK_PIN_0_PJ5    = ADF_CCK_ENCODE( 0u, GPIO_PORT_J, GPIO_PIN_ID_5 , GPIO_ALT_FUNC_3 ), /**< CCK0 PJ5 */
#endif
#if defined(ADF1)
    ADF_CCK_PIN_1_PE5    = ADF_CCK_ENCODE( 1u, GPIO_PORT_E, GPIO_PIN_ID_5 , GPIO_ALT_FUNC_1 ), /**< CCK1 PE5 */
    ADF_CCK_PIN_1_PF14   = ADF_CCK_ENCODE( 1u, GPIO_PORT_F, GPIO_PIN_ID_14, GPIO_ALT_FUNC_1 ), /**< CCK1 PF14 */
    ADF_CCK_PIN_1_PG7    = ADF_CCK_ENCODE( 1u, GPIO_PORT_G, GPIO_PIN_ID_7 , GPIO_ALT_FUNC_1 ), /**< CCK1 PG7 */
#endif
#if defined(STM32H5E5xx) || \
    defined(STM32H5F5xx)
    ADF_CCK_PIN_1_PJ6    = ADF_CCK_ENCODE( 1u, GPIO_PORT_J, GPIO_PIN_ID_6 , GPIO_ALT_FUNC_3 ), /**< CCK1 PJ6 */
#endif
    ADF_CLOCK_PIN_UNUSED = ADF_PIN_CODE_UNUSED, /**< No pin assigned */
}   adf_ClockPin_t;

#endif /* ADF_ADF_PINS_H */
