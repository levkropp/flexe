cmake_minimum_required(VERSION 3.14)
project(xtensa-emulator C)
set(CMAKE_C_STANDARD 17)

# Default to Release build (enables -O3)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# Profile-guided optimization (PGO)
# Usage:
#   1. cmake -B build-pgo -DPGO=generate &&
#      cmake --build build-pgo --target xtensa-emu
#   2. ./build-pgo/xtensa-emu -q -c 100000000 -s firmware.elf firmware.bin
#   3. cmake -B build-pgo -DPGO=use &&
#      cmake --build build-pgo --target xtensa-emu
set(PGO "" CACHE STRING "PGO mode: 'generate' to collect profiles, 'use' to apply them")
# Older build trees cached this string-valued setting as a BOOL because it was
# previously declared with option(). Migrate the normal disabled value in
# place so developers do not need to throw away their build directories.
if(PGO STREQUAL "OFF")
    set(PGO "" CACHE STRING "PGO mode: 'generate' to collect profiles, 'use' to apply them" FORCE)
endif()
set_property(CACHE PGO PROPERTY STRINGS "" generate use)
set(PREDECODE_FLASH_MB "4" CACHE STRING "Pre-decode table flash coverage in MB (0=disabled, 2/4/8/16)")
# -march=native bakes the building machine's CPU into the binary, which is
# what you want locally and not what you want on a shared CI runner: the
# result is unreproducible, and a runner whose feature set the compiler
# dislikes fails the build outright under -Werror for reasons that have
# nothing to do with the code.
# Interpreter sampling profiler. Off by default: the runtime flag check costs
# ~3% in the dispatch loop even when the profiler is disabled.
option(FLEXE_PROFILE "Build the interpreter sampling profiler" OFF)
if(FLEXE_PROFILE)
    add_compile_definitions(FLEXE_PROFILE_BUILD=1)
endif()

option(NATIVE_ARCH "Tune Release builds for the building machine's CPU" ON)
option(FLEXE_LTO "Enable LTO in optimized production builds" ON)
option(FLEXE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(FLEXE_CCACHE "Use ccache automatically when it is available" ON)

if(FLEXE_CCACHE AND NOT MSVC AND NOT CMAKE_C_COMPILER_LAUNCHER)
    find_program(FLEXE_CCACHE_EXECUTABLE ccache)
    if(FLEXE_CCACHE_EXECUTABLE)
        # Keep the automatic choice out of the cache so FLEXE_CCACHE=OFF
        # also takes effect when an existing build tree is reconfigured.
        set(CMAKE_C_COMPILER_LAUNCHER "${FLEXE_CCACHE_EXECUTABLE}")
        message(STATUS "Compiler cache: ${FLEXE_CCACHE_EXECUTABLE}")
    endif()
endif()

if(FLEXE_SANITIZERS AND MSVC)
    message(FATAL_ERROR "FLEXE_SANITIZERS requires GCC or Clang")
endif()
if(NOT PGO STREQUAL "" AND
   NOT PGO STREQUAL "generate" AND
   NOT PGO STREQUAL "use")
    message(FATAL_ERROR "PGO must be empty, 'generate', or 'use' (got '${PGO}')")
endif()
if(FLEXE_SANITIZERS AND PGO)
    message(FATAL_ERROR "FLEXE_SANITIZERS and PGO are separate build modes")
endif()

# LTO and native tuning are independent controls for optimized GCC/Clang
# builds: disabling expensive whole-program links must not silently make the
# resulting emulator less representative of a normal local build.
if(CMAKE_BUILD_TYPE STREQUAL "Release" OR
   CMAKE_BUILD_TYPE STREQUAL "RelWithDebInfo")
    if(NOT MSVC AND NATIVE_ARCH)
        add_compile_options(-march=native)
    endif()
    if(FLEXE_LTO AND NOT FLEXE_SANITIZERS)
        include(CheckIPOSupported)
        check_ipo_supported(RESULT IPO_SUPPORTED)
        if(IPO_SUPPORTED AND NOT PGO)
            set(CMAKE_INTERPROCEDURAL_OPTIMIZATION TRUE)
        endif()
    endif()
endif()

if(FLEXE_SANITIZERS)
    message(STATUS "Sanitizers: address,undefined at -O1 (LTO disabled)")
    # RelWithDebInfo otherwise selects -O2. Sanitizer builds are substantially
    # cheaper at -O1 while retaining optimized control flow and useful stacks.
    add_compile_options(
        -fsanitize=address,undefined -fno-omit-frame-pointer -O1)
    add_link_options(-fsanitize=address,undefined)
endif()

if(PGO STREQUAL "generate")
    message(STATUS "PGO: generating profile data")
    add_compile_options(-fprofile-generate)
    add_link_options(-fprofile-generate)
    set(PGO_NOWARN "-Wno-error")
    # Disable LTO during profile generation (conflicts with PGO on some GCC versions)
    set(CMAKE_INTERPROCEDURAL_OPTIMIZATION FALSE)
elseif(PGO STREQUAL "use")
    message(STATUS "PGO: using profile data for optimization")
    add_compile_options(-fprofile-use -fprofile-correction)
    add_link_options(-fprofile-use)
    set(PGO_NOWARN "-Wno-error")
    # Re-enable LTO for PGO use builds
    include(CheckIPOSupported)
    check_ipo_supported(RESULT IPO_SUPPORTED)
    if(IPO_SUPPORTED AND FLEXE_LTO)
        set(CMAKE_INTERPROCEDURAL_OPTIMIZATION TRUE)
    endif()
endif()

# Library (core emulator)
set(LIB_SOURCES
    src/target.c
    src/assist_debug.c
    src/xtensa.c
    src/pie.c
    src/window_accel.c
    src/profile.c
    src/xtensa_disasm.c
    src/memory.c
    src/flash_mmu.c
    src/esp32s3_extmem.c
    src/efuse.c
    src/apb_saradc.c
    src/gpio.c
    src/gdma.c
    src/i2s_v2.c
    src/lcd_cam.c
    src/rmt_v1.c
    src/io_mux.c
    src/rtc_cntl.c
    src/rtc_io.c
    src/regi2c.c
    src/radio.c
    src/sens.c
    src/touch_v2.c
    src/cpu_gpio.c
    src/sensitive_memprot.c
    src/syscon_memory.c
    src/system_clock.c
    src/systimer.c
    src/timer_group.c
    src/usb_serial_jtag.c
    src/spi_mem.c
    src/firmware_scan.c
    src/loader.c
    src/rom_elf.c
    src/peripherals.c
    src/spi_display.c
    src/sx127x.c
    src/axp192.c
    src/ublox_gps.c
    src/rom_stubs.c
    src/elf_symbols.c
    src/freertos_stubs.c
    src/esp_timer_stubs.c
    src/display_stubs.c
    src/touch_stubs.c
    src/sdcard_stubs.c
    src/guest_call.c
    src/wifi_stubs.c
    src/vfs_stubs.c
    src/bt_stubs.c
    src/sha_stubs.c
    src/aes_stubs.c
    src/mpi_stubs.c
    src/flexe_session.c
    src/savestate.c
    src/hierarchical_trace.c
    src/sandbox_input.c
    src/sandbox_events.c
    src/uart_tcp.c
    src/ble_hci.c
    src/aot.c
)

# JIT compiler: x86-64 and ARM64, non-MSVC
if(NOT MSVC AND CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64|arm64|aarch64")
    list(APPEND LIB_SOURCES src/jit.c)
    message(STATUS "JIT compiler enabled (${CMAKE_SYSTEM_PROCESSOR})")
    set(FLEXE_HAS_JIT TRUE)
else()
    list(APPEND LIB_SOURCES src/jit_stub.c)
    message(STATUS "JIT compiler disabled (requires x86-64/ARM64, non-MSVC) — using no-op stubs")
endif()

if(MSVC)
    list(APPEND LIB_SOURCES src/msvc_compat.c)
endif()

if(FLEXE_HAS_JIT)
    add_compile_definitions(FLEXE_HAS_JIT=1)
endif()

add_library(xtensa-emu-lib STATIC ${LIB_SOURCES})
target_include_directories(xtensa-emu-lib PUBLIC src/)
find_package(OpenSSL REQUIRED)
find_package(Threads REQUIRED)

if(MSVC)
    find_package(ZLIB REQUIRED)
    target_link_libraries(xtensa-emu-lib PUBLIC
        OpenSSL::SSL OpenSSL::Crypto ZLIB::ZLIB Threads::Threads)
    target_compile_options(xtensa-emu-lib PRIVATE /W4 /wd4100 /wd4244 /wd4267 /MP)
    target_compile_definitions(xtensa-emu-lib PRIVATE _CRT_SECURE_NO_WARNINGS)
    target_compile_definitions(xtensa-emu-lib PUBLIC PREDECODE_FLASH_MB=${PREDECODE_FLASH_MB})
else()
    target_link_libraries(xtensa-emu-lib PUBLIC
        m z Threads::Threads OpenSSL::SSL OpenSSL::Crypto)
    target_compile_options(xtensa-emu-lib PRIVATE
        -Wall -Wextra -Werror -Wno-unused-parameter ${PGO_NOWARN})
    target_compile_definitions(xtensa-emu-lib PUBLIC
        PREDECODE_FLASH_MB=${PREDECODE_FLASH_MB})

    # Disable stack protector on hot-path files (saves ~3-4% from canary checks)
    set_source_files_properties(src/xtensa.c src/window_accel.c src/memory.c
        src/jit.c
        PROPERTIES COMPILE_OPTIONS "-fno-stack-protector")
endif()

# Main executable
add_executable(xtensa-emu src/main.c src/host_net_slirp.c)
target_link_libraries(xtensa-emu PRIVATE xtensa-emu-lib)
if(UNIX)
    find_package(PkgConfig QUIET)
    if(PkgConfig_FOUND)
        pkg_check_modules(SLIRP QUIET IMPORTED_TARGET slirp>=4.9.0)
        if(SLIRP_FOUND)
            target_link_libraries(xtensa-emu PRIVATE PkgConfig::SLIRP)
            target_compile_definitions(xtensa-emu PRIVATE FLEXE_HAS_SLIRP=1)
            message(STATUS "S3 user-mode Ethernet host forwarding enabled (libslirp)")
        endif()
    endif()
endif()
if(MSVC)
    target_compile_options(xtensa-emu PRIVATE /W4 /wd4100 /wd4244 /wd4267)
    target_compile_definitions(xtensa-emu PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(xtensa-emu PRIVATE -Wall -Wextra -Werror -Wno-unused-parameter ${PGO_NOWARN})
endif()
# AOT dlopen plugins call back into mem_read*/mem_write*; export them.
if(APPLE)
    target_link_options(xtensa-emu PRIVATE -Wl,-export_dynamic)
elseif(NOT MSVC)
    target_link_options(xtensa-emu PRIVATE -rdynamic)
endif()

# Developer-only binaries are explicit targets.  Keeping them out of `all`
# makes an ordinary production build link the emulator once, while CI and the
# documented test commands still request exactly what they need.
set(TEST_SOURCES
    tests/test_main.c
    tests/test_decode.c
    tests/test_cached_interpreter.c
    tests/test_alu.c
    tests/test_shift.c
    tests/test_move.c
    tests/test_loadstore.c
    tests/test_memory.c
    tests/test_code_coherence.c
    tests/test_flash_mmu.c
    tests/test_efuse.c
    tests/test_gpio.c
    tests/test_io_mux.c
    tests/test_rtc_cntl.c
    tests/test_rtc_io.c
    tests/test_sens.c
    tests/test_touch_v2.c
    tests/test_pie.c
    tests/test_apb_saradc.c
    tests/test_radio.c
    tests/test_esp32s3_extmem.c
    tests/test_assist_debug.c
    tests/test_sensitive_memprot.c
    tests/test_system_clock.c
    tests/test_syscon_memory.c
    tests/test_sandbox_input.c
    tests/test_uart_tcp.c
    tests/test_ble_hci.c
    tests/test_systimer.c
    tests/test_timer_group.c
    tests/test_rmt_v1.c
    tests/test_i2s_v2.c
    tests/test_lcd_cam.c
    tests/test_twai.c
    tests/test_pcnt.c
    tests/test_mcpwm.c
    tests/test_ledc_v1.c
    tests/test_usb_serial_jtag.c
    tests/test_spi_mem.c
    tests/test_firmware_scan.c
    tests/test_loader.c
    tests/test_target.c
    tests/test_rom_elf.c
    tests/test_branch.c
    tests/test_loop.c
    tests/test_integration.c
    tests/test_window.c
    tests/test_guest_call.c
    tests/test_exception.c
    tests/test_boolean.c
    tests/test_mac16.c
    tests/test_fp_ldst.c
    tests/test_fp_arith.c
    tests/test_peripherals.c
    tests/test_sx127x.c
    tests/test_axp192.c
    tests/test_ublox_gps.c
    tests/test_crypto.c
    tests/test_wifi_stubs.c
    tests/test_bt_stubs.c
    tests/test_rom_stubs.c
    tests/test_debug.c
    tests/test_memory_map.c
    tests/test_freertos.c
    tests/test_esp_timer.c
    tests/test_firmware_compat.c)
if(FLEXE_HAS_JIT)
    list(APPEND TEST_SOURCES tests/test_jit.c)
endif()
add_executable(xtensa-tests EXCLUDE_FROM_ALL ${TEST_SOURCES})
target_link_libraries(xtensa-tests PRIVATE xtensa-emu-lib)
if(MSVC)
    target_compile_options(xtensa-tests PRIVATE /W4 /wd4100 /wd4244 /wd4267)
    target_compile_definitions(xtensa-tests PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(xtensa-tests PRIVATE -Wall -Wextra -Werror -Wno-unused-parameter ${PGO_NOWARN})
endif()

# Disassembler tool
add_executable(xt-dis EXCLUDE_FROM_ALL tools/xt-dis.c)
target_link_libraries(xt-dis PRIVATE xtensa-emu-lib)
if(MSVC)
    target_compile_options(xt-dis PRIVATE /W4 /wd4100)
    target_compile_definitions(xt-dis PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(xt-dis PRIVATE -Wall -Wextra -Werror -Wno-unused-parameter ${PGO_NOWARN})
endif()

# Trace filter tool
add_executable(trace-filter EXCLUDE_FROM_ALL tools/trace-filter.c)
if(MSVC)
    target_compile_options(trace-filter PRIVATE /W4 /wd4100)
    target_compile_definitions(trace-filter PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(trace-filter PRIVATE -Wall -Wextra -Werror -Wno-unused-parameter ${PGO_NOWARN})
endif()

# Optional POSIX integration runners. Firmware images and Arduino CLI stay
# outside the core build; these targets provide their host-side harnesses.
if(UNIX)
    function(add_flexe_runner target source)
        # Each runner links the full emulator. Keep these opt-in so an edit to
        # the core does not relink every fixture during an ordinary build.
        add_executable(${target} EXCLUDE_FROM_ALL tools/${source})
        target_link_libraries(${target} PRIVATE xtensa-emu-lib)
        target_compile_options(${target} PRIVATE
            -Wall -Wextra -Werror -Wno-unused-parameter ${PGO_NOWARN})
    endfunction()

    add_flexe_runner(flexe-stock-rom-test stock_rom_test.c)
    add_flexe_runner(flexe-generic-rom-test generic_rom_test.c)
    add_flexe_runner(flexe-bench-compute bench_compute.c)
    add_flexe_runner(flexe-agon-vdp-test agon_vdp_test.c)

    # Hardware fixtures used to be one executable apiece.  That made a core
    # edit relink the emulator dozens of times before the behavior gates could
    # start.  Compile each small harness as a renamed entry point and link one
    # multicall binary instead; the fixture scripts select the entry by name.
    # Keep the individual targets below for compatibility with direct users.
    set(FLEXE_FIXTURE_ENTRY_OBJECTS)
    set(FLEXE_FIXTURE_DECLARATIONS)
    set(FLEXE_FIXTURE_TABLE)
    function(add_flexe_fixture_entry entry source)
        string(REPLACE "-" "_" entry_symbol "${entry}")
        string(REPLACE "_" "-" entry_name "${entry}")
        set(object_target "flexe-fixture-${entry}-entry")
        add_library(${object_target} OBJECT EXCLUDE_FROM_ALL tools/${source})
        target_link_libraries(${object_target} PRIVATE xtensa-emu-lib)
        target_compile_definitions(${object_target} PRIVATE
            "main=flexe_fixture_${entry_symbol}_main"
            "emu_app_running=flexe_fixture_${entry_symbol}_app_running")
        target_compile_options(${object_target} PRIVATE
            -Wall -Wextra -Werror -Wno-unused-parameter ${PGO_NOWARN})
        list(APPEND FLEXE_FIXTURE_ENTRY_OBJECTS
            "$<TARGET_OBJECTS:${object_target}>")
        string(APPEND FLEXE_FIXTURE_DECLARATIONS
            "int flexe_fixture_${entry_symbol}_main(int argc, char **argv);\n")
        string(APPEND FLEXE_FIXTURE_TABLE
            "    {\"${entry_name}\", flexe_fixture_${entry_symbol}_main},\n")
        set(FLEXE_FIXTURE_ENTRY_OBJECTS
            "${FLEXE_FIXTURE_ENTRY_OBJECTS}" PARENT_SCOPE)
        set(FLEXE_FIXTURE_DECLARATIONS
            "${FLEXE_FIXTURE_DECLARATIONS}" PARENT_SCOPE)
        set(FLEXE_FIXTURE_TABLE "${FLEXE_FIXTURE_TABLE}" PARENT_SCOPE)
    endfunction()

    add_flexe_fixture_entry(analog_dac analog_dac_test.c)
    add_flexe_fixture_entry(deep_sleep deep_sleep_test.c)
    add_flexe_fixture_entry(emac_hal emac_hal_test.c)
    add_flexe_fixture_entry(esp_timer esp_timer_test.c)
    add_flexe_fixture_entry(event_group event_group_test.c)
    add_flexe_fixture_entry(frc_timer frc_timer_test.c)
    add_flexe_fixture_entry(frt_timer frt_timer_test.c)
    add_flexe_fixture_entry(gpio_isr gpio_isr_test.c)
    add_flexe_fixture_entry(guest_clock guest_clock_test.c)
    add_flexe_fixture_entry(i2c_slave i2c_slave_test.c)
    add_flexe_fixture_entry(i2c_wire i2c_wire_test.c)
    add_flexe_fixture_entry(i2s_dma i2s_dma_test.c)
    add_flexe_fixture_entry(ledc_pwm ledc_pwm_test.c)
    add_flexe_fixture_entry(mcpwm_motor mcpwm_motor_test.c)
    add_flexe_fixture_entry(pcnt_pulse pcnt_pulse_test.c)
    add_flexe_fixture_entry(rmt_tx rmt_tx_test.c)
    add_flexe_fixture_entry(rtc_gpio rtc_gpio_test.c)
    add_flexe_fixture_entry(rtc_i2c rtc_i2c_test.c)
    add_flexe_fixture_entry(scheduler scheduler_test.c)
    add_flexe_fixture_entry(sdio_slave sdio_slave_test.c)
    add_flexe_fixture_entry(sdmmc_host sdmmc_host_test.c)
    add_flexe_fixture_entry(sigmadelta sigmadelta_test.c)
    add_flexe_fixture_entry(spi_master spi_master_test.c)
    add_flexe_fixture_entry(task_queue task_queue_test.c)
    add_flexe_fixture_entry(task_wdt task_wdt_test.c)
    add_flexe_fixture_entry(timer_group timer_group_test.c)
    add_flexe_fixture_entry(touch_pad touch_pad_test.c)
    add_flexe_fixture_entry(twai_bus twai_bus_test.c)
    add_flexe_fixture_entry(uhci_dma uhci_dma_test.c)
    add_flexe_fixture_entry(wifi_client wifi_client_test.c)
    add_flexe_fixture_entry(wifi_ap wifi_ap_test.c)
    add_flexe_fixture_entry(s3_rmt_rx s3_rmt_rx_test.c)
    add_flexe_fixture_entry(s3_idf_usb_serial_jtag
        s3_idf_usb_serial_jtag_test.c)
    add_flexe_fixture_entry(s3_idf_gpio_isr s3_idf_gpio_isr_test.c)
    add_flexe_fixture_entry(s3_idf_i2c_master s3_idf_i2c_master_test.c)
    add_flexe_fixture_entry(s3_idf_i2s_std s3_idf_i2s_std_test.c)
    add_flexe_fixture_entry(s3_idf_camera s3_idf_camera_test.c)
    add_flexe_fixture_entry(s3_idf_adc_continuous
        s3_idf_adc_continuous_test.c)
    add_flexe_fixture_entry(s3_idf_touch s3_idf_touch_test.c)

    # The driver-level EMAC gate intentionally reuses the HAL harness with an
    # extra command-line mode rather than compiling a second entry object.
    string(APPEND FLEXE_FIXTURE_TABLE
        "    {\"emac-driver\", flexe_fixture_emac_hal_main},\n")
    configure_file(tools/fixture_test.c.in
        ${CMAKE_CURRENT_BINARY_DIR}/fixture_test.c @ONLY)

    add_executable(flexe-fixture-test EXCLUDE_FROM_ALL
        ${CMAKE_CURRENT_BINARY_DIR}/fixture_test.c
        ${FLEXE_FIXTURE_ENTRY_OBJECTS})
    target_link_libraries(flexe-fixture-test PRIVATE xtensa-emu-lib)
    target_compile_options(flexe-fixture-test PRIVATE
        -Wall -Wextra -Werror -Wno-unused-parameter ${PGO_NOWARN})

    add_flexe_runner(flexe-analog-dac-test analog_dac_test.c)
    add_flexe_runner(flexe-deep-sleep-test deep_sleep_test.c)
    add_flexe_runner(flexe-emac-hal-test emac_hal_test.c)
    add_flexe_runner(flexe-esp-timer-test esp_timer_test.c)
    add_flexe_runner(flexe-event-group-test event_group_test.c)
    add_flexe_runner(flexe-frc-timer-test frc_timer_test.c)
    add_flexe_runner(flexe-frt-timer-test frt_timer_test.c)
    add_flexe_runner(flexe-gpio-isr-test gpio_isr_test.c)
    add_flexe_runner(flexe-guest-clock-test guest_clock_test.c)
    add_flexe_runner(flexe-i2c-slave-test i2c_slave_test.c)
    add_flexe_runner(flexe-i2c-wire-test i2c_wire_test.c)
    add_flexe_runner(flexe-i2s-dma-test i2s_dma_test.c)
    add_flexe_runner(flexe-ledc-pwm-test ledc_pwm_test.c)
    add_flexe_runner(flexe-mcpwm-motor-test mcpwm_motor_test.c)
    add_flexe_runner(flexe-pcnt-pulse-test pcnt_pulse_test.c)
    add_flexe_runner(flexe-rmt-tx-test rmt_tx_test.c)
    add_flexe_runner(flexe-s3-rmt-rx-test s3_rmt_rx_test.c)
    add_flexe_runner(flexe-s3-idf-usb-serial-jtag-test s3_idf_usb_serial_jtag_test.c)
    add_flexe_runner(flexe-s3-idf-gpio-isr-test s3_idf_gpio_isr_test.c)
    add_flexe_runner(flexe-s3-idf-i2c-master-test s3_idf_i2c_master_test.c)
    add_flexe_runner(flexe-s3-idf-i2s-std-test s3_idf_i2s_std_test.c)
    add_flexe_runner(flexe-s3-idf-camera-test s3_idf_camera_test.c)
    add_flexe_runner(flexe-s3-idf-adc-continuous-test
        s3_idf_adc_continuous_test.c)
    add_flexe_runner(flexe-s3-idf-touch-test s3_idf_touch_test.c)
    add_flexe_runner(flexe-rtc-gpio-test rtc_gpio_test.c)
    add_flexe_runner(flexe-rtc-i2c-test rtc_i2c_test.c)
    add_flexe_runner(flexe-scheduler-test scheduler_test.c)
    add_flexe_runner(flexe-sdio-slave-test sdio_slave_test.c)
    add_flexe_runner(flexe-sdmmc-host-test sdmmc_host_test.c)
    add_flexe_runner(flexe-sigmadelta-test sigmadelta_test.c)
    add_flexe_runner(flexe-spi-master-test spi_master_test.c)
    add_flexe_runner(flexe-task-queue-test task_queue_test.c)
    add_flexe_runner(flexe-task-wdt-test task_wdt_test.c)
    add_flexe_runner(flexe-timer-group-test timer_group_test.c)
    add_flexe_runner(flexe-touch-pad-test touch_pad_test.c)
    add_flexe_runner(flexe-twai-bus-test twai_bus_test.c)
    add_flexe_runner(flexe-uhci-dma-test uhci_dma_test.c)
    add_flexe_runner(flexe-wifi-client-test wifi_client_test.c)
    add_flexe_runner(flexe-wifi-ap-test wifi_ap_test.c)
endif()
