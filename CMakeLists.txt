cmake_minimum_required(VERSION 3.16 FATAL_ERROR)
project(atmegavm VERSION 0.2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Choose the type of build." FORCE)
endif()

set(ATMEGAVM_GUI_BACKEND "auto" CACHE STRING "GUI backend: auto, win32, gtk3, none")
set_property(CACHE ATMEGAVM_GUI_BACKEND PROPERTY STRINGS auto win32 gtk3 none)
option(ATMEGAVM_BUILD_TESTS "Build unit and JIT differential tests" ON)

set(CORE_SOURCES
        src/path_util.h
        src/app_settings.cpp src/app_settings.h
        src/json_lite.cpp src/json_lite.h
        src/png_encode.cpp src/png_encode.h
        src/mcp_server.cpp src/mcp_server.h
        src/signal_bus.cpp src/signal_bus.h
        src/board_config.cpp src/board_config.h
        src/firmware_loader.cpp src/firmware_loader.h
        src/stk500.cpp src/stk500.h
        src/arduino_link.cpp src/arduino_link.h
        src/soc.h
        src/comp.cpp src/comp.h
        src/vbus.cpp src/vbus.h
        src/vflash.cpp src/vflash.h
        src/vsram.cpp src/vsram.h
        src/vusart.cpp src/vusart.h
        src/portx.cpp src/portx.h
        src/vadc.cpp src/vadc.h
        src/vtimer.cpp src/vtimer.h
        src/vextint.cpp src/vextint.h
        src/vspi.cpp src/vspi.h
        src/vtwi.cpp src/vtwi.h
        src/veeprom.cpp src/veeprom.h
        src/i2c_devices.cpp src/i2c_devices.h
        src/ssd1306.cpp src/ssd1306.h
        src/vcd_writer.cpp src/vcd_writer.h
        src/vcpu.cpp src/vcpu.h
        src/vjit.cpp src/vjit.h
        src/atmega32.cpp src/atmega32.h
        src/gui/spicboard_ui.cpp src/gui/spicboard_ui.h
)

add_library(atmegavm_core STATIC ${CORE_SOURCES})
target_include_directories(atmegavm_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
if(WIN32)
    target_link_libraries(atmegavm_core PUBLIC ws2_32)
endif()

if(MSVC)
    target_compile_options(atmegavm_core PRIVATE /W4 /wd4100 /wd4244 /wd4267 /GS)
else()
    target_compile_options(atmegavm_core PRIVATE -Wall -Wextra -Wno-unused-parameter)
    if(UNIX AND NOT APPLE)
        target_compile_options(atmegavm_core PRIVATE
            -fstack-protector-strong -fPIE
            $<$<NOT:$<CONFIG:Debug>>:-U_FORTIFY_SOURCE>
            $<$<NOT:$<CONFIG:Debug>>:-D_FORTIFY_SOURCE=2>)
    endif()
endif()

# Resolve GUI backend
set(RESOLVED_GUI "none")
if(ATMEGAVM_GUI_BACKEND STREQUAL "auto")
    if(WIN32)
        set(RESOLVED_GUI "win32")
    else()
        find_package(PkgConfig QUIET)
        if(PkgConfig_FOUND)
            pkg_check_modules(GTK3 QUIET IMPORTED_TARGET gtk+-3.0)
            if(GTK3_FOUND)
                set(RESOLVED_GUI "gtk3")
            endif()
        endif()
    endif()
elseif(ATMEGAVM_GUI_BACKEND STREQUAL "win32")
    set(RESOLVED_GUI "win32")
elseif(ATMEGAVM_GUI_BACKEND STREQUAL "gtk3")
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(GTK3 REQUIRED IMPORTED_TARGET gtk+-3.0)
    set(RESOLVED_GUI "gtk3")
elseif(ATMEGAVM_GUI_BACKEND STREQUAL "none")
    set(RESOLVED_GUI "none")
else()
    message(FATAL_ERROR "Unknown ATMEGAVM_GUI_BACKEND='${ATMEGAVM_GUI_BACKEND}' (expected auto, win32, gtk3, or none)")
endif()

message(STATUS "atmegavm GUI backend: ${RESOLVED_GUI}")

set(APP_SOURCES
        src/main.cpp
        src/machine.cpp src/machine.h
)

if(RESOLVED_GUI STREQUAL "win32")
    list(APPEND APP_SOURCES src/gui/platform_win32.cpp)
elseif(RESOLVED_GUI STREQUAL "gtk3")
    list(APPEND APP_SOURCES src/gui/platform_gtk3.cpp)
endif()

add_executable(atmegavm ${APP_SOURCES})
target_link_libraries(atmegavm PRIVATE atmegavm_core)

if(RESOLVED_GUI STREQUAL "win32")
    target_compile_definitions(atmegavm PRIVATE ATMEGAVM_GUI_MODERN=1)
    target_link_libraries(atmegavm PRIVATE user32 gdi32 comdlg32)
elseif(RESOLVED_GUI STREQUAL "gtk3")
    target_compile_definitions(atmegavm PRIVATE ATMEGAVM_GUI_MODERN=1)
    target_link_libraries(atmegavm PRIVATE PkgConfig::GTK3)
endif()

if(MSVC)
    target_compile_options(atmegavm PRIVATE /W4 /wd4100 /GS)
    # Note: /guard:cf is intentionally omitted because the x86-64 JIT executes indirect calls
    # into dynamically allocated code pages without SetProcessValidCallTargets.
    target_link_options(atmegavm PRIVATE /DYNAMICBASE /NXCOMPAT /HIGHENTROPYVA)
else()
    target_compile_options(atmegavm PRIVATE -Wall -Wextra)
    if(UNIX AND NOT APPLE)
        target_compile_options(atmegavm PRIVATE
            -fstack-protector-strong -fPIE
            $<$<NOT:$<CONFIG:Debug>>:-U_FORTIFY_SOURCE>
            $<$<NOT:$<CONFIG:Debug>>:-D_FORTIFY_SOURCE=2>)
        target_link_options(atmegavm PRIVATE -pie -Wl,-z,relro,-z,now -Wl,-z,noexecstack)
    endif()
endif()

if(ATMEGAVM_BUILD_TESTS)
    enable_testing()
    add_executable(atmegavm_tests tests/test_atmegavm.cpp)
    target_link_libraries(atmegavm_tests PRIVATE atmegavm_core)
    if(MSVC)
        target_compile_options(atmegavm_tests PRIVATE /W4 /wd4100 /GS)
        target_link_options(atmegavm_tests PRIVATE /DYNAMICBASE /NXCOMPAT /HIGHENTROPYVA)
    else()
        target_compile_options(atmegavm_tests PRIVATE -Wall -Wextra)
        if(UNIX AND NOT APPLE)
            target_compile_options(atmegavm_tests PRIVATE
                -fstack-protector-strong -fPIE
                $<$<NOT:$<CONFIG:Debug>>:-U_FORTIFY_SOURCE>
                $<$<NOT:$<CONFIG:Debug>>:-D_FORTIFY_SOURCE=2>)
            target_link_options(atmegavm_tests PRIVATE -pie -Wl,-z,relro,-z,now -Wl,-z,noexecstack)
        endif()
    endif()
    add_test(
        NAME atmegavm_unit_tests
        COMMAND atmegavm_tests
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    )
endif()
