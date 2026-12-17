# ADF Peripheral Driver

This module provides an abstraction layer for the **audio digital filter** (`ADF`) of STM32 MCUs: the receiver of the bit-stream of
**one PDM digital microphone** (or a pair on one data line) with the CIC and the reshape filter, the high-pass filter and the gain,
producing the PCM audio samples, together with the **sound activity detector** that watches the signal level while the rest of the
MCU sleeps and wakes it when a sound (a voice) is detected. It offers the continuous acquisition with the DMA streaming, the
configuration of the detector and the clock generation for the microphones. It is a low-level MCAL module: it owns the ADF hardware, the
application and the other modules never touch the registers.

The public interface (`Adf_Port.h`, `Adf_Types.h`) is **identical for all supported families**. The implementation
for a family lives in its own branch (`Dev/<Family>` for development, `Releases/<Family>` for the released versions), so
a module or an application written against the interface does not change when the MCU family changes.

This README is the landing page and the **specification of the interface** (master). The family branches contain their
own README with everything that is specific to the family: the instances of the device, their settings and the status of
the implementation.

> **Status: implemented for STM32H5** (branch `Dev/STM32H5`, see "STM32H5 implementation" below for the status and for the
> deviations from this specification). Other families follow.

---

## Intent and purpose

- The ADF is the **always-listening front end** of a voice or a sound activated product: the microphone and the filter run in a very
  low power state in the low-power mode, and the **sound activity detector (SAD)** compares the level of the audio (a smoothed value of the signal
  against a noise threshold) and raises the wake-up event when the sound appears. The application then switches to the full audio chain.
- It is the small sibling of the MDF: **one serial input, one filter path**, the 24-bit output, the CIC (sinc4 / sinc5) with the adjustable decimation, the reshape and the
  high-pass filters, the gain, plus the SAD and the clock absence detector. The user describes the audio format ("16 kHz microphone, 2 MHz clock"), the module calculates
  the dividers and the filter orders as in the Mdf module.
- The **trigger** of the acquisition can be the SAD (the audio is captured only when a sound is detected: the voice-triggered recording) or a signal from another peripheral.
- The module hides the differences between the families: the number of the serial interfaces, the SAD parameters and the low-power domain differ, the interface stays the same.

What the module is **not**: it does not recognise the speech or the keywords (a model on the top of the samples), and it does not process the audio after the filter.

---

## Concept

| Item | Meaning |
|---|---|
| **Serial interface** | The PDM input (`ADF_SITF_PDM`, `SPI`, `MANCHESTER`), the clock output divider for the microphone (1 ... 3.2 MHz typical), the sampling edge (a stereo pair shares the line on the two edges). |
| **Filter** | The output rate, the CIC order and the decimation, the reshape filter, the high-pass filter, the gain, the resolution. |
| **Sound activity detector** (`adf_SadConfig_t`) | The mode (the detection of the sound against the noise floor or an absolute threshold), the frame size and the hysteresis, the noise estimation (the learning of the background level), the hangover time after the sound disappears, the event. |
| **Acquisition** | Continuous, single, or triggered by the SAD / an external trigger. |
| **Stream** | The buffer and the callbacks for the samples. |

Rules:

1. `Adf_Init` configures the clock, the serial interface and the pins and leaves the filter stopped. The filter configuration is changed only while it is stopped.
2. `Adf_Set_AcquisitionStart` starts the acquisition (the SAD may be armed first and the acquisition is then started by its trigger). The samples are streamed by the DMA with
   the half and the complete callbacks, as in the Mdf module.
3. The SAD works with the **noise learning** phase (the module measures the background for a configurable time and sets the threshold above it) or with fixed thresholds; its
   event is delivered to the `SadCallback` and can wake the MCU from the Stop mode on the families whose ADF works in the low-power domain.
4. The output rate is calculated and returned as in the Mdf module; an impossible rate is rejected.
5. The overrun, the clock absence and the (optional) saturation are reported by the error callback.
6. All parameters are checked before a register is written.

---

## Supported families

Every family gets its own story, its own tasks and its own branches `Dev/<Family>` and `Releases/<Family>` cut from this
master.

| Family | Branch | Filter | Status |
|---|---|---|---|
| STM32H5 | `Dev/STM32H5` | `ADF1` on the STM32H5E / H5F lines: one serial input (PDM, SPI, Manchester), 2 common clocks, one filter path (CIC sinc4 / sinc5, reshape, high-pass, gain), the sound activity detector, the clock absence detector, 24-bit output, DMA | implemented (Dev/STM32H5) |
| STM32U5 | `Dev/STM32U5` | `ADF1` (with `MDF1`) in the low-power domain on the lines that have it | planned |
| STM32U3 | `Dev/STM32U3` | device dependent | planned |
| STM32F4, STM32F7, STM32G4, STM32H7, STM32L4 | `Dev/STM32F4` ... | no ADF on the device - the module is a stub that returns `ADF_REQUEST_ERROR` | planned |

A function without a meaning in a family stays in the interface, returns `ADF_REQUEST_ERROR` and suppresses the unused
parameters (for example a SAD parameter the detector of the device does not have).

---

## Public interface in short (proposal)

| Group | Functions |
|---|---|
| Module management | `Adf_Get_ModuleVersion`, `Adf_Init`, `Adf_Deinit`, `Adf_Task`, `Adf_Get_DefaultConfig` |
| Settings | `Adf_Set_SitfConfig`, `Adf_Set_ClockConfig`, `Adf_Set_FilterConfig`, `Adf_Get_OutputRate`, `Adf_Set_Gain` |
| Acquisition | `Adf_Set_AcquisitionStart`, `Adf_Set_AcquisitionStop`, `Adf_Get_Sample`, `Adf_Get_FilterState` |
| Streaming | `Adf_Set_StreamStart`, `Adf_Set_StreamStop`, `Adf_Get_XferError` |
| Sound activity detector | `Adf_Set_SadConfig`, `Adf_Set_SadActive`, `Adf_Set_SadInactive`, `Adf_Get_SadState`, `Adf_Get_NoiseLevel` |
| Interrupts | `Adf_Set_IrqPriority` / `Get`, the callbacks are a part of the configuration |
| Pins | `Adf_InitSdGpio`, `Adf_InitClockGpio` |

```c
adf_ModuleVersion_t Adf_Get_ModuleVersion     ( void );

adf_RequestState_t  Adf_Init                  ( const adf_Config_t * const adfConfig );
adf_RequestState_t  Adf_Deinit                ( void );
void                Adf_Task                  ( void );
adf_RequestState_t  Adf_Get_DefaultConfig     ( adf_Config_t * const adfConfig );

adf_RequestState_t  Adf_Set_FilterConfig      ( const adf_FilterConfig_t * const filterConfig );
adf_RequestState_t  Adf_Set_AcquisitionStart  ( void );
adf_RequestState_t  Adf_Set_AcquisitionStop   ( void );
adf_RequestState_t  Adf_Set_StreamStart       ( const adf_StreamRequest_t * const streamRequest );

adf_RequestState_t  Adf_Set_SadConfig         ( const adf_SadConfig_t * const sadConfig );
adf_RequestState_t  Adf_Set_SadActive         ( void );
adf_RequestState_t  Adf_Get_SadState          ( adf_SadState_t * const sadState );
adf_RequestState_t  Adf_Get_NoiseLevel        ( adf_Level_t * const noiseLevel );
```

Every function returns `ADF_REQUEST_OK` / `ADF_REQUEST_ERROR` and checks its parameters and the state of the module
before it touches a register.

| Type | Meaning |
|---|---|
| `adf_Config_t` | Kernel clock source, the serial interface, the filter, the SAD, transfer mode, DMA channel, pins, callbacks, interrupt priority |
| `adf_SadConfig_t` | Mode, frame size, hysteresis, the noise learning time, the thresholds, the hangover |
| `adf_SadState_t` | `ADF_SAD_IDLE`, `ADF_SAD_LEARNING`, `ADF_SAD_MONITORING`, `ADF_SAD_SOUND_DETECTED` |
| Callbacks | `StreamHalfCallback`, `StreamCompleteCallback`, `SadCallback( state )`, `ErrorCallback` |

---

## Usage

### A voice-activated recorder that sleeps until a sound appears

```c
#include "Adf_Port.h"

static adf_Sample_t recording[ 2u * 320u ];

static void App_SoundDetected( adf_SadState_t sadState ) { /* the MCU is awake: start the full audio chain */ }

adf_Config_t       adfConfig;
adf_FilterConfig_t filterConfig;
adf_SadConfig_t    sadConfig;

(void)Adf_Get_DefaultConfig( &adfConfig );
adfConfig.Sitf.Mode      = ADF_SITF_PDM;
adfConfig.Sitf.ClockHz   = 2048000u;
adfConfig.SadCallback    = App_SoundDetected;
(void)Adf_Init( &adfConfig );

filterConfig.OutputRate  = 16000u;
filterConfig.CicOrder    = ADF_CIC_SINC4;
(void)Adf_Set_FilterConfig( &filterConfig );

sadConfig = adfConfig.Sad;                                   /* the default: noise learning for 1 s, then the detection above it */
(void)Adf_Set_SadConfig( &sadConfig );
(void)Adf_Set_SadActive();
/* enter the Stop mode: the SAD event wakes the MCU, then Adf_Set_StreamStart( &stream ) records the sound */
```

---

## Behaviour and limits

- **Noise learning.** The SAD needs a quiet environment during the learning; a sound in this phase raises the threshold (the module can repeat the learning on request).
- **Low power.** The SAD works in the low-power modes only on the families whose ADF is in the low-power domain and only with the kernel clock that runs there; the consumption
  is dominated by the microphone and its clock.
- **Settling.** The filters have the settling time after the start; the first samples are discarded.
- **Not part of the first version:** the keyword spotting, the automatic gain control, the two-microphone beam-forming, the sound classification.

---

## Dependencies

- **Rcc** - peripheral clock, the kernel clock source and its frequency, the clock request in the low-power modes
- **Nvic** and **Exti** - the interrupt and the wake-up line of the SAD
- **Gpio** - the serial data and clock pins
- **Gpdma** - DMA transfers of the samples
- **RAL (Register Abstraction Layer)** - used internally to access the registers

All mandatory RCC, NVIC, EXTI, GPIO and DMA configurations are handled internally.

---

## Testing

- **Unit tests** (host, Unity + CMock + RegMem): the output rate search, the filter and the SAD configuration to register mapping, the SAD state machine (learning, monitoring,
  sound, hangover), the stream flow, the rejected changes of a running filter.
- **Integration tests** (target, probe-rs): a generated PDM stream (a timer / the GPIO modulator) converted and compared, the SAD detection of a tone burst against the noise
  floor, the wake-up from the Stop mode.

---

## Interface conventions

The module follows the common rules of the MCAL layer, so that it behaves like the other modules:

- **Lists instead of free members.** Everything that the hardware restricts (the pins, the kernel clock sources, the DMA
  channels, the triggers and the other selectable sources) is a `typedef enum` list with exactly the items that are valid
  for the device line; a pin is an item `ADF_<SIGNAL>_PIN_<INSTANCE>_P<port><pin>` and there is an `*_UNUSED` item. A choice
  that is not in the list cannot be written.
- **Own peripheral only.** The module calls only the registers / LL functions of its own peripheral. The clocks, the
  interrupts, the pins, the DMA and the EXTI lines go through the API of the Rcc, Nvic, Gpio, Gpdma and Exti modules; a
  missing function is added to that module, it is not bypassed.
- **Init verifies itself.** `Adf_Init` checks the result at the end; when it is not as required, the module is
  deinitialized and an error is returned. The waiting for the hardware is a loop on the register state with a timeout,
  never a blind delay.
- **Transfer modes.** Where the module moves data, the POLL (served by `Adf_Task`), ISR and DMA modes have the same
  configuration structure, the same request and the same callbacks (error, half transfer, transfer complete).
- **Flags and states are enums of the module** (`adf_FunctionState_t`, `adf_FlagState_t`), the limits and the constants are
  named, there are no magic numbers in the interface.
- **Unsupported functions stay.** A function without a meaning in a family keeps its signature, suppresses the unused
  parameters and returns `ADF_REQUEST_ERROR`.
- **Documentation.** Every function and type has a Doxygen description, the main header has the `\defgroup`.

---

## Repository layout and branches

The master holds this README and the license. The family branches (`Dev/<Family>`, `Releases/<Family>`) hold:

| Path | Content |
|---|---|
| `README.md` | README of the family: the instances of the device, specifics, errata, status |
| `Adf_Port.h`, `Adf_Types.h` | Public interface (identical in all families) |
| `Adf*.c`, `Adf.h` | Implementation of the family |
| `CMakeLists.txt` | Library `Adf_Lib` of the EmBi platform |
| `Tests/UnitTests` | Unit tests (Unity + CMock + RegMem) |
| `Tests/IntegrationTests` | Integration tests on the target (probe-rs) |

A change of the public interface is made in all families.

---

## CMake integration

```cmake
target_link_libraries( User_Lib PRIVATE Adf_Lib )
```

1. Link `Adf_Lib` to your CMake library.
2. Include `Adf_Port.h` in your project.
3. Configure the module as needed for your hardware.

---

## STM32H5 implementation (branch `Dev/STM32H5`)

**Status.** The module is implemented for STM32H5 (`ADF1` of the STM32H5E4, H5E5, H5F4 and H5F5 lines; the other STM32H5 lines
have no ADF and every function returns `ADF_REQUEST_ERROR`, `Adf_Get_ModuleVersion` still returns the version). The unit tests run
on the 12 STM32H5 lines (host, Unity + CMock + RegMem). The integration tests are compiled for the target, they were not run on
hardware (no board of the test agent has the ADF), the errata of the STM32H5E4 / H5E5 / H5F4 / H5F5 lines were not available for
the implementation (not verified). The CMSIS headers describe the ADF with the register types of the MDF (`MDF_TypeDef`,
`MDF_Filter_TypeDef`), the module uses them in `Adf_Reg.c` only.

| File | Content |
|---|---|
| `Adf_Types.h`, `Adf_Port.h` | Public interface, `Adf_Pins.h` holds the generated pin lists (STM32CubeMX database) |
| `Adf.c` | Module management, clock generator and serial interface, clock plan, filter configuration (decimation search, gain), pins |
| `Adf_Acq.c` | Acquisition, stream (POLL, ISR, DMA), error reports, interrupt of the filter |
| `Adf_Sad.c` | Sound activity detector: configuration, enabling, state, noise level, event |
| `Adf_Reg.c`, `Adf_Reg.h` | Private register component (global block and the register block of the filter) |
| `Adf.h` | Private declarations shared by the sources and the unit tests |

**Functions in short.**
- `Adf_Init` enables the kernel clock (`Rcc`, one of five sources), calculates the clock plan (the processing clock divider and
  the common clock divider for the bit clock of the serial interface within the limits of its type: PDM = LF_MASTER SPI, SPI,
  Manchester), programs and verifies the clock generator and the serial interface, configures the pins and the interrupt. The
  filter and the detector are left stopped. On a failure the module is deinitialized.
- `Adf_Set_FilterConfig` searches the decimation of the CIC filter (Sinc4: 2 .. 76, Sinc5: 2 .. 32) for the output rate within
  `RateTolerance`, checks that the processing clock is fast enough for the reshape filter (24 clock periods per sample), selects
  the gain (`ADF_GAIN_AUTO` is the highest gain that keeps a full-scale input without a saturation) and writes the registers with a
  read-back. `Adf_Get_OutputRate` returns the achieved rate. The filter is configured only while it is stopped.
- Stream: `Adf_Set_StreamStart` arms the buffer (POLL: `Adf_Task`, ISR: the filter interrupt, DMA: one Gpdma channel), the samples
  flow while the acquisition runs; the half and the end of the buffer are reported by the callbacks, a lost sample (FIFO overrun), a
  reshape filter overrun, a saturation, the clock absence of an SPI / Manchester interface and a DMA error by the error callback
  (`Adf_Get_XferError`).
- Sound activity detector: `Adf_Set_SadConfig` writes the mode, the frame size, the hysteresis, the threshold, the minimum noise
  level, the learning frames, the noise slope, the hangover, the event and the capture mode while the detector is disabled;
  `Adf_Set_SadActive` enables it (the detector learns the noise first, `ADF_SAD_LEARNING`); `Adf_Get_SadState` and
  `Adf_Get_NoiseLevel` read its state and the estimated ambient noise level; the event (`SDDETF`) calls the `SadCallback` with the
  state of the detector.

**Deviations from the specification above (the interface of this README is the proposal, the implementation changes these items).**
1. The sample (`adf_Sample_t`) is the signed word of the data register: 24 significant bits left aligned in the bits 31 .. 8
   (shift right by 8 for the integer value). With `ADF_RESOLUTION_16` the lower bits are cleared by `Adf_Get_Sample`, `Adf_Task` and
   the interrupt; the DMA copies the register word, so the bits 15 .. 8 of a DMA sample are not cleared.
2. The high-pass corner is relative to the output rate (`ADF_HIGHPASS_0_00125` is 20 Hz at 16 kHz), the device has four corners.
3. `adf_SitfMode_t` has `ADF_SITF_MANCHESTER_INV` (rising edge is 1); `ADF_SITF_PDM` is the LF_MASTER SPI mode. `Sitf.ClockHz` is
   the bit clock, `Clock.CckMode` selects the direction of the common clock pins and `Clock.MinProcClockHz` raises the processing
   clock. The serial interface has no dedicated clock input pin (the device has `ADF_CCK0` and `ADF_CCK1` only).
4. `adf_FilterConfig_t` has `Input` (the clock edge that samples the bitstream: a stereo pair shares the line), `RateTolerance`,
   `Reshape`, `DiscardCnt`, `AcqMode` (continuous, single), `TriggerSrc` (none, EXTI line 15) and `TriggerEdge`; the gain is in the
   tenths of a decibel (the nearest lower step of the device) or `ADF_GAIN_AUTO`. The window mode and the data of the ADC are not
   used. The detector of the device cannot start the acquisition as a trigger; it controls the transfer of the samples instead
   (`adf_SadConfig_t.Capture`: not transferred, only in the sound state, all the time).
5. `adf_SadConfig_t` has `FrameSize`, `Hysteresis`, `Threshold` (3.5 .. 30.1 dB above the level), `NoiseMin`, `LearnFrames`
   (the learning time is the frames times the frame size at the output rate: 32 frames of 512 samples at 16 kHz is one second),
   `NoiseSlope`, `Hangover`, `EventOnExit` (the event when the sound state ends as well) and `Capture`; the hysteresis cannot be used
   in `ADF_SAD_MODE_NOISE`. The learning of the noise is repeated by disabling and enabling the detector.
6. `Adf_Set_SadActive` starts the acquisition of the filter when it is stopped, because the detector works on the samples of the
   filter; `Adf_Set_SadInactive` disables the detector and leaves the filter running (`Adf_Set_AcquisitionStop`). A stream is armed
   with `Adf_Set_StreamStart` while the filter runs (the DMA request is enabled by the acquisition start in the DMA mode, because
   the bit is protected while the filter is active). A one shot stream ends when the buffer is full (the acquisition goes on); a
   circular DMA stream is armed again by the transfer complete interrupt (the Gpdma module has no cyclic transfer), the buffer has at
   most 16383 samples. The Gpdma request line of the filter is `GPDMA_REQ_ADF1_FLT0` (150).
7. `Adf_Get_NoiseLevel` returns the value that the hardware latched and clears the flag that refreshes it (the next call returns the
   next value); a disabled detector returns 0. The sound level is not part of the interface. `Adf_Set_IrqPriority` /
   `Adf_Get_IrqPriority` have one priority for the filter interrupt. The Exti module is not used: the interrupt of the filter
   (`ADF1_FLT0`) is the wake-up source in the Stop mode (the ADF is autonomous in the Stop modes, RM0517), this was not verified on
   hardware.
8. Not part of this version: the window mode, the data of the ADCs, the bitstream delay, the ADF trigger output (TRGO) and the
   sound level read-out; the clock configuration needs the filter and the detector stopped.

**Usage (STM32H5E5, a PDM microphone at 16 kHz on the common clock 0 of 2.048 MHz, the detector wakes the application).**

```c
adf_Config_t       adfConfig;
adf_FilterConfig_t filterConfig;

(void)Adf_Get_DefaultConfig( &adfConfig );
adfConfig.Sitf.Mode    = ADF_SITF_PDM;
adfConfig.Sitf.ClockHz = 2048000u;
adfConfig.SdPin        = ADF_SD_PIN_0_PE4;
adfConfig.CckPin[ ADF_CCK_0 ] = ADF_CCK_PIN_0_PE2;
adfConfig.SadCallback  = App_SoundDetected;
(void)Adf_Init( &adfConfig );

filterConfig.Input         = ADF_INPUT_SITF_RISING;
filterConfig.OutputRate    = 16000u;
filterConfig.RateTolerance = 10u;
filterConfig.CicOrder      = ADF_CIC_SINC5;
filterConfig.Reshape       = ADF_FUNCTION_ACTIVE;
filterConfig.HighPass      = ADF_HIGHPASS_0_00125;
filterConfig.Gain          = ADF_GAIN_AUTO;
filterConfig.Resolution    = ADF_RESOLUTION_24;
filterConfig.DiscardCnt    = 0u;
filterConfig.AcqMode       = ADF_ACQ_CONTINUOUS;
filterConfig.TriggerSrc    = ADF_TRIGGER_NONE;
filterConfig.TriggerEdge   = ADF_TRIGGER_EDGE_RISING;
(void)Adf_Set_FilterConfig( &filterConfig );

(void)Adf_Set_SadActive();     /* the default detector configuration of Adf_Init: learns for one second, then detects */
/* enter the Stop mode: the event wakes the MCU, App_SoundDetected( ADF_SAD_SOUND_DETECTED ) runs, then Adf_Set_StreamStart() */
```

---

## License

This project is licensed under the **Creative Commons Attribution-NonCommercial 4.0 International (CC BY-NC 4.0)**.

You are free to use, modify, and share this work for **non-commercial purposes**, provided appropriate credit is given.

See [LICENSE.md](LICENSE.md) for full terms or visit [creativecommons.org/licenses/by-nc/4.0](https://creativecommons.org/licenses/by-nc/4.0/).

---

## Authors

- **Mr.Nobody** - [embedbits.com](https://embedbits.com)

Contributions are welcome! Please open a pull request.
