cmake_minimum_required(VERSION 3.22)

project(ene1_drv_spi_check C ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_executable(ene1_drv_spi_check.elf
    SpiCheck/main.c
    Core/Src/system_stm32g4xx.c
    Core/Src/stm32g4xx_hal_msp.c
    startup_stm32g431xx.s
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_cortex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash_ramfunc.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_gpio.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pwr.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pwr_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_rcc.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_rcc_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_spi.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_spi_ex.c
)

add_executable(ene1_u_phase_pwm_check.elf
    UPhasePwmCheck/main.c
    Core/Src/system_stm32g4xx.c
    Core/Src/stm32g4xx_hal_msp.c
    startup_stm32g431xx.s
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_cortex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash_ramfunc.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_gpio.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pwr.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pwr_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_rcc.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_rcc_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_spi.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_spi_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_tim.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_tim_ex.c
)

add_executable(ene1_u_gpio_pin_check.elf
    UPhaseGpioCheck/main.c
    Core/Src/system_stm32g4xx.c
    Core/Src/stm32g4xx_hal_msp.c
    startup_stm32g431xx.s
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_cortex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash_ramfunc.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_gpio.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pwr.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pwr_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_rcc.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_rcc_ex.c
)

target_include_directories(ene1_drv_spi_check.elf PRIVATE
    Core/Inc
    Drivers/STM32G4xx_HAL_Driver/Inc
    Drivers/STM32G4xx_HAL_Driver/Inc/Legacy
    Drivers/CMSIS/Device/ST/STM32G4xx/Include
    Drivers/CMSIS/Include
)
target_include_directories(ene1_u_phase_pwm_check.elf PRIVATE
    Core/Inc
    Drivers/STM32G4xx_HAL_Driver/Inc
    Drivers/STM32G4xx_HAL_Driver/Inc/Legacy
    Drivers/CMSIS/Device/ST/STM32G4xx/Include
    Drivers/CMSIS/Include
)
target_include_directories(ene1_u_gpio_pin_check.elf PRIVATE
    Core/Inc
    Drivers/STM32G4xx_HAL_Driver/Inc
    Drivers/STM32G4xx_HAL_Driver/Inc/Legacy
    Drivers/CMSIS/Device/ST/STM32G4xx/Include
    Drivers/CMSIS/Include
)
target_compile_definitions(ene1_drv_spi_check.elf PRIVATE
    USE_HAL_DRIVER
    STM32G431xx
    $<$<CONFIG:Debug>:DEBUG>
)
target_compile_definitions(ene1_u_phase_pwm_check.elf PRIVATE
    USE_HAL_DRIVER
    STM32G431xx
    $<$<CONFIG:Debug>:DEBUG>
)
target_compile_definitions(ene1_u_gpio_pin_check.elf PRIVATE
    USE_HAL_DRIVER
    STM32G431xx
    $<$<CONFIG:Debug>:DEBUG>
)
target_compile_options(ene1_drv_spi_check.elf PRIVATE
    -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
    -Wall -Wextra -Wshadow -Wdouble-promotion
    -ffunction-sections -fdata-sections
    $<$<CONFIG:Debug>:-O0;-g3>
    $<$<CONFIG:Release>:-Os;-g0>
)
target_compile_options(ene1_u_phase_pwm_check.elf PRIVATE
    -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
    -Wall -Wextra -Wshadow -Wdouble-promotion
    -ffunction-sections -fdata-sections
    $<$<CONFIG:Debug>:-O0;-g3>
    $<$<CONFIG:Release>:-Os;-g0>
)
target_compile_options(ene1_u_gpio_pin_check.elf PRIVATE
    -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
    -Wall -Wextra -Wshadow -Wdouble-promotion
    -ffunction-sections -fdata-sections
    $<$<CONFIG:Debug>:-O0;-g3>
    $<$<CONFIG:Release>:-Os;-g0>
)
target_link_options(ene1_drv_spi_check.elf PRIVATE
    -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
    -Wl,--gc-sections
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/ene1_drv_spi_check.map
    -Wl,--print-memory-usage
)
target_link_options(ene1_u_phase_pwm_check.elf PRIVATE
    -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
    -Wl,--gc-sections
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/ene1_u_phase_pwm_check.map
    -Wl,--print-memory-usage
)
target_link_options(ene1_u_gpio_pin_check.elf PRIVATE
    -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
    -Wl,--gc-sections
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/ene1_u_gpio_pin_check.map
    -Wl,--print-memory-usage
)
target_link_libraries(ene1_drv_spi_check.elf PRIVATE m)
target_link_libraries(ene1_u_phase_pwm_check.elf PRIVATE m)
target_link_libraries(ene1_u_gpio_pin_check.elf PRIVATE m)

set_target_properties(ene1_drv_spi_check.elf PROPERTIES SUFFIX "")
set_target_properties(ene1_u_phase_pwm_check.elf PROPERTIES SUFFIX "")
set_target_properties(ene1_u_gpio_pin_check.elf PROPERTIES SUFFIX "")

# Compile the same TIM1 initialization without the DRV/SPI startup sequence.
get_target_property(u_phase_sources ene1_u_phase_pwm_check.elf SOURCES)
add_executable(ene1_u_phase_timer_only.elf ${u_phase_sources})
foreach(prop INCLUDE_DIRECTORIES COMPILE_DEFINITIONS COMPILE_OPTIONS LINK_LIBRARIES)
    get_target_property(u_phase_property ene1_u_phase_pwm_check.elf ${prop})
    set_property(TARGET ene1_u_phase_timer_only.elf PROPERTY ${prop} "${u_phase_property}")
endforeach()
get_target_property(u_phase_link_options ene1_u_phase_pwm_check.elf LINK_OPTIONS)
string(REPLACE "ene1_u_phase_pwm_check.map" "ene1_u_phase_timer_only.map"
    u_phase_link_options "${u_phase_link_options}")
target_link_options(ene1_u_phase_timer_only.elf PRIVATE ${u_phase_link_options})
target_compile_definitions(ene1_u_phase_timer_only.elf PRIVATE U_PHASE_TIMER_ONLY=1)
set_target_properties(ene1_u_phase_timer_only.elf PROPERTIES SUFFIX "")

# Standalone six-step/CAN bring-up image. Shares the proven U-phase SPI code.
get_target_property(open_loop_sources ene1_u_phase_pwm_check.elf SOURCES)
list(REMOVE_ITEM open_loop_sources UPhasePwmCheck/main.c)
list(APPEND open_loop_sources OpenLoopCan/main.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_adc.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_adc_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_fdcan.c)
add_executable(ene1_open_loop_can.elf ${open_loop_sources})
foreach(prop INCLUDE_DIRECTORIES COMPILE_DEFINITIONS COMPILE_OPTIONS LINK_LIBRARIES)
    get_target_property(open_loop_property ene1_u_phase_pwm_check.elf ${prop})
    set_property(TARGET ene1_open_loop_can.elf PROPERTY ${prop} "${open_loop_property}")
endforeach()
get_target_property(open_loop_link_options ene1_u_phase_pwm_check.elf LINK_OPTIONS)
string(REPLACE "ene1_u_phase_pwm_check.map" "ene1_open_loop_can.map"
    open_loop_link_options "${open_loop_link_options}")
target_link_options(ene1_open_loop_can.elf PRIVATE ${open_loop_link_options})
set_target_properties(ene1_open_loop_can.elf PROPERTIES SUFFIX "")

# Open-loop sine PWM/CAN test image, separate from six-step bring-up.
get_target_property(sine_sources ene1_open_loop_can.elf SOURCES)
list(REMOVE_ITEM sine_sources OpenLoopCan/main.c)
list(APPEND sine_sources SinePwmCan/main.c)
add_executable(ene1_sine_pwm_can.elf ${sine_sources})
foreach(prop INCLUDE_DIRECTORIES COMPILE_DEFINITIONS COMPILE_OPTIONS LINK_LIBRARIES)
    get_target_property(sine_property ene1_open_loop_can.elf ${prop})
    set_property(TARGET ene1_sine_pwm_can.elf PROPERTY ${prop} "${sine_property}")
endforeach()
get_target_property(sine_link_options ene1_open_loop_can.elf LINK_OPTIONS)
string(REPLACE "ene1_open_loop_can.map" "ene1_sine_pwm_can.map"
    sine_link_options "${sine_link_options}")
target_link_options(ene1_sine_pwm_can.elf PRIVATE ${sine_link_options})
set_target_properties(ene1_sine_pwm_can.elf PROPERTIES SUFFIX "")

# Hall-locked high-speed sine PWM bench image. Keep the proven open-loop image.
get_target_property(hall_sine_sources ene1_sine_pwm_can.elf SOURCES)
list(REMOVE_ITEM hall_sine_sources SinePwmCan/main.c)
list(REMOVE_ITEM hall_sine_sources
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_fdcan.c)
list(APPEND hall_sine_sources HallSineCan/main.c)
list(APPEND hall_sine_sources
    HallSineCan/usb_irq.c
    HallSineCan/sysmem.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pcd.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pcd_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_ll_usb.c
    Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c
    Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c
    Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.c
    Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c
    USB_Device/App/usb_device.c
    USB_Device/App/usbd_cdc_if.c
    USB_Device/App/usbd_desc.c
    USB_Device/Target/usbd_conf.c)
add_executable(ene1_hall_sine_usb.elf ${hall_sine_sources})
foreach(prop INCLUDE_DIRECTORIES COMPILE_DEFINITIONS COMPILE_OPTIONS LINK_LIBRARIES)
    get_target_property(hall_sine_property ene1_sine_pwm_can.elf ${prop})
    set_property(TARGET ene1_hall_sine_usb.elf PROPERTY ${prop} "${hall_sine_property}")
endforeach()
get_target_property(hall_sine_link_options ene1_sine_pwm_can.elf LINK_OPTIONS)
string(REPLACE "ene1_sine_pwm_can.map" "ene1_hall_sine_usb.map"
    hall_sine_link_options "${hall_sine_link_options}")
target_link_options(ene1_hall_sine_usb.elf PRIVATE ${hall_sine_link_options})
target_compile_options(ene1_hall_sine_usb.elf PRIVATE -O2)
target_include_directories(ene1_hall_sine_usb.elf PRIVATE
    USB_Device/App
    USB_Device/Target
    Middlewares/ST/STM32_USB_Device_Library/Core/Inc
    Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc)
set_target_properties(ene1_hall_sine_usb.elf PROPERTIES SUFFIX "")

# Hall wiring/sequence diagnostic. No SPI, CAN, timer or gate outputs start.
get_target_property(hall_sources ene1_u_phase_pwm_check.elf SOURCES)
list(REMOVE_ITEM hall_sources UPhasePwmCheck/main.c)
list(APPEND hall_sources HallCheck/main.c)
add_executable(ene1_hall_check.elf ${hall_sources})
foreach(prop INCLUDE_DIRECTORIES COMPILE_DEFINITIONS COMPILE_OPTIONS LINK_LIBRARIES)
    get_target_property(hall_property ene1_u_phase_pwm_check.elf ${prop})
    set_property(TARGET ene1_hall_check.elf PROPERTY ${prop} "${hall_property}")
endforeach()
get_target_property(hall_link_options ene1_u_phase_pwm_check.elf LINK_OPTIONS)
string(REPLACE "ene1_u_phase_pwm_check.map" "ene1_hall_check.map"
    hall_link_options "${hall_link_options}")
target_link_options(ene1_hall_check.elf PRIVATE ${hall_link_options})
set_target_properties(ene1_hall_check.elf PROPERTIES SUFFIX "")

# FOC application with CubeMX-preserved USER CODE hooks in Core/Src/main.c.
get_target_property(foc_sources ene1_u_phase_pwm_check.elf SOURCES)
list(REMOVE_ITEM foc_sources UPhasePwmCheck/main.c)
list(APPEND foc_sources
    Core/Src/main.c
    Core/Src/foc_fw.c
    Core/Src/foc_cal.c
    Bsp/PID/Src/pid.c
    HallSineCan/sysmem.c
    Core/Src/foc_hw.c
    Core/Src/stm32g4xx_it.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_adc.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_adc_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_fdcan.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pcd.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pcd_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_ll_usb.c
    Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c
    Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c
    Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.c
    Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c
    USB_Device/App/usb_device.c
    USB_Device/App/usbd_cdc_if.c
    USB_Device/App/usbd_desc.c
    USB_Device/Target/usbd_conf.c)
add_executable(ene1_foc.elf ${foc_sources})
target_link_libraries(ene1_foc.elf PRIVATE m)
foreach(prop INCLUDE_DIRECTORIES COMPILE_DEFINITIONS COMPILE_OPTIONS LINK_LIBRARIES)
    get_target_property(foc_property ene1_u_phase_pwm_check.elf ${prop})
    set_property(TARGET ene1_foc.elf PROPERTY ${prop} "${foc_property}")
endforeach()
get_target_property(foc_link_options ene1_u_phase_pwm_check.elf LINK_OPTIONS)
string(REPLACE "ene1_u_phase_pwm_check.map" "ene1_foc.map"
    foc_link_options "${foc_link_options}")
target_link_options(ene1_foc.elf PRIVATE ${foc_link_options})
target_include_directories(ene1_foc.elf PRIVATE
    Bsp/PID/Inc
    USB_Device/App
    USB_Device/Target
    Middlewares/ST/STM32_USB_Device_Library/Core/Inc
    Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc)
# Keep the explicit bring-up entry points available in this diagnostic ELF
# even before the FOC application calls them from its control loop.
target_link_options(ene1_foc.elf PRIVATE
    -Wl,--undefined=FocHw_PrepareGateDriver
    -Wl,--undefined=FocHw_SetPwmTicks
    -Wl,--undefined=FocHw_Arm)
set_target_properties(ene1_foc.elf PROPERTIES SUFFIX "")

# Standalone Hall angle calibration image. Keep Core/Src/main.c available for
# the user's in-progress FOC controller.
get_target_property(hall_cal_sources ene1_foc.elf SOURCES)
list(REMOVE_ITEM hall_cal_sources Core/Src/main.c)
list(APPEND hall_cal_sources HallCal/main.c)
add_executable(ene1_hall_cal.elf ${hall_cal_sources})
foreach(prop INCLUDE_DIRECTORIES COMPILE_DEFINITIONS COMPILE_OPTIONS LINK_LIBRARIES)
    get_target_property(hall_cal_property ene1_foc.elf ${prop})
    set_property(TARGET ene1_hall_cal.elf PROPERTY ${prop} "${hall_cal_property}")
endforeach()
target_compile_definitions(ene1_hall_cal.elf PRIVATE ENE1_HALL_CAL)
# The 20 kHz floating-point current loop must not run with the inherited
# Debug -O0 setting. Keep debug symbols, but optimize this bench image.
target_compile_options(ene1_hall_cal.elf PRIVATE -O2)
get_target_property(hall_cal_link_options ene1_foc.elf LINK_OPTIONS)
string(REPLACE "ene1_foc.map" "ene1_hall_cal.map"
    hall_cal_link_options "${hall_cal_link_options}")
target_link_options(ene1_hall_cal.elf PRIVATE ${hall_cal_link_options})
set_target_properties(ene1_hall_cal.elf PROPERTIES SUFFIX "")
