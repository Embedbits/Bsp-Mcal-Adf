/**
 * \author Mr.Nobody
 * \file Adf_Port.h
 * \ingroup Adf
 * \brief Adf module public interface header file
 *
 * This file contains the public interface of the module, identical for all
 * supported families. Include this file to use the module from an application
 * or from another module. Every function is documented at its definition in
 * Adf.c and Adf_Acq.c (on the lines without the ADF peripheral every function
 * returns an error).
 *
 */
#ifndef ADF_ADF_PORT_H
#define ADF_ADF_PORT_H
#ifdef __cplusplus
extern "C" {
#endif
/* ============================= INCLUDES =================================== */
#include "Adf_Types.h"                      /* Module types definition        */
/* ============================= TYPEDEFS =================================== */
/* ========================= SYMBOLIC CONSTANTS ============================= */
/* ========================= EXPORTED MACROS ================================ */
/* ========================= EXPORTED VARIABLES ============================= */
/* ======================== EXPORTED FUNCTIONS ============================== */

/* --------------------------- Module management ----------------------------- */
adf_ModuleVersion_t Adf_Get_ModuleVersion   ( void );
adf_RequestState_t  Adf_Init                ( const adf_Config_t * const adfConfig );
adf_RequestState_t  Adf_Deinit              ( void );
void                Adf_Task                ( void );
adf_RequestState_t  Adf_Get_DefaultConfig   ( adf_Config_t * const adfConfig );

/* ----------------------------- Serial interface ---------------------------- */
adf_RequestState_t  Adf_Set_SitfConfig      ( const adf_SitfConfig_t * const sitfConfig );
adf_RequestState_t  Adf_Set_ClockConfig     ( const adf_ClockConfig_t * const clockConfig );

/* ---------------------------------- Filter --------------------------------- */
adf_RequestState_t  Adf_Set_FilterConfig    ( const adf_FilterConfig_t * const filterConfig );
adf_RequestState_t  Adf_Get_OutputRate      ( adf_Frequency_Hz_t * const outputRate );
adf_RequestState_t  Adf_Set_Gain            ( adf_Gain_t gain );

/* ------------------------------- Acquisition ------------------------------- */
adf_RequestState_t  Adf_Set_AcquisitionStart( void );
adf_RequestState_t  Adf_Set_AcquisitionStop ( void );
adf_RequestState_t  Adf_Get_Sample          ( adf_Sample_t * const sample );
adf_RequestState_t  Adf_Get_FilterState     ( adf_FilterState_t * const filterState );

/* -------------------------------- Streaming -------------------------------- */
adf_RequestState_t  Adf_Set_StreamStart     ( const adf_StreamRequest_t * const streamRequest );
adf_RequestState_t  Adf_Set_StreamStop      ( void );
adf_RequestState_t  Adf_Get_XferError       ( adf_ErrorMask_t * const errorMask );

/* ------------------------- Sound activity detector ------------------------- */
adf_RequestState_t  Adf_Set_SadConfig       ( const adf_SadConfig_t * const sadConfig );
adf_RequestState_t  Adf_Set_SadActive       ( void );
adf_RequestState_t  Adf_Set_SadInactive     ( void );
adf_RequestState_t  Adf_Get_SadState        ( adf_SadState_t * const sadState );
adf_RequestState_t  Adf_Get_NoiseLevel      ( adf_Level_t * const noiseLevel );

/* -------------------------------- Interrupts ------------------------------- */
adf_RequestState_t  Adf_Set_IrqPriority     ( adf_IrqPrio_t irqPriority );
adf_RequestState_t  Adf_Get_IrqPriority     ( adf_IrqPrio_t * const irqPriority );

/* ------------------------------------ Pins ----------------------------------- */
adf_RequestState_t  Adf_InitSdGpio          ( adf_SdPin_t sdPin );
adf_RequestState_t  Adf_InitClockGpio       ( adf_ClockPin_t clockPin );

#ifdef __cplusplus
}
#endif
#endif /* ADF_ADF_PORT_H */
