#===================== Integration tests configuration ========================#
# Integration tests of Adf module on target (board with an ADF: STM32H5E4 / H5E5 / H5F4 / H5F5). Registered in module
# CMakeLists.txt by IntegrationTesting_AddPath() and created by
# IntegrationTesting_Generate() in "IntegrationTest" build
# (see EmBi_Platform/CMake/IntegrationTesting/README.md).
#
# The test set is independent - target interface (entry point, initialization,
# fault handlers, system reset) is implemented by ItTarget_Adf.c and
# all libraries of the firmware are listed here.

# StartUp calls BspMain() - the entry point of the test firmware is provided by
# the test set (BspMain.h, ItTarget_Adf.c)
if(NOT TARGET BspMain_Lib)
    add_library(BspMain_Lib INTERFACE)
    target_include_directories(BspMain_Lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
endif()

IntegrationTesting_Add_Test(
    NAME            Adf
    TEST_SOURCE     ItTest_Adf.c
    SOURCES         ItTarget_Adf.c      # Target interface of the test set
    LINK_LIBS       StartUp_Lib         # Startup code (calls BspMain)
                    Nvic_Lib            # Fault handlers, system reset (ItTarget)
                    Adf_Lib
                    Gpio_Lib            # Pin configuration
                    Rcc_Lib             # Kernel clock
                    Gpdma_Lib           # Stream transfers in the DMA mode
    TIMEOUT         60
)
