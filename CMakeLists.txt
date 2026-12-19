cmake_minimum_required(VERSION 3.20)

set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/Project/GCC/arm-none-eabi.cmake")
set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
project(remote_controller LANGUAGES C ASM)

set(linker_script "${CMAKE_CURRENT_SOURCE_DIR}/Project/GCC/gd32c113cb.ld")
set(cpu_options -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)

add_executable(remote_controller
    Project/GCC/startup_gd32c11x.S
    Application/main.c
    app/encos_motor.c
    app/joystick.c
    app/joystick_calibration.c
    app/canfd_bridge.c
    app/canfd_address.c
    app/flash_record.c
    CMSIS/GD/GD32C11x/Source/system_gd32c11x.c
    FWLIB/Source/gd32c11x_adc.c
    FWLIB/Source/gd32c11x_can.c
    FWLIB/Source/gd32c11x_gpio.c
    FWLIB/Source/gd32c11x_rcu.c
    FWLIB/Source/gd32c11x_dbg.c
    FWLIB/Source/gd32c11x_fmc.c
    FWLIB/Source/gd32c11x_misc.c
)
set_target_properties(remote_controller PROPERTIES
    SUFFIX ".elf"
    LINK_DEPENDS "${linker_script}"
    ADDITIONAL_CLEAN_FILES "remote_controller.map"
)
target_compile_features(remote_controller PRIVATE c_std_11)
target_compile_definitions(remote_controller PRIVATE GD32C11X)
target_include_directories(remote_controller PRIVATE
    Application app CMSIS CMSIS/GD/GD32C11x/Include FWLIB/Include
)
target_compile_options(remote_controller PRIVATE
    ${cpu_options} --specs=nano.specs
    -Wall -Wextra -ffunction-sections -fdata-sections
    "$<$<CONFIG:Debug>:-Og;-g3>"
)
target_link_options(remote_controller PRIVATE
    ${cpu_options} --specs=nano.specs -nostartfiles
    "-T${linker_script}"
    -Wl,-Map=remote_controller.map,--gc-sections,--print-memory-usage,-z,noexecstack
)

add_custom_command(
    OUTPUT remote_controller.hex remote_controller.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:remote_controller> remote_controller.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:remote_controller> remote_controller.bin
    DEPENDS remote_controller
    VERBATIM
)
add_custom_target(firmware ALL DEPENDS remote_controller.hex remote_controller.bin)
