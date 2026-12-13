# SPDX-License-Identifier: MIT
#
# Simulation daemons of the SDR boards: the gateware in Verilator behind the
# "verilator" transport of usdr-lib. See README.md.
#
#   cmake -S tools/verilator -B build-vsim -DUSDR_LIB_DIR=/path/to/usdr-lib
#   cmake --build build-vsim -j

cmake_minimum_required(VERSION 3.16)
project(usdr-vsim C CXX)

set(USDR_LIB_DIR "" CACHE PATH "Checkout of usdr-lib (https://github.com/wavelet-lab/usdr-lib)")
set(VSIM_BOARDS "usdr;xsdr" CACHE STRING "Boards to build a daemon for")
option(VSIM_NATIVE "Optimize for the CPU of this machine" ON)
set(VSIM_THREADS 1 CACHE STRING "Threads evaluating the Verilated model (1: single threaded)")
option(VSIM_TRACE "Build in waveform dump (--wave); makes the simulation slower" OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# The link protocol (vpu.h) and the socket helpers (unix_vll.c) come from the
# host library, so both ends always agree.
set(VLL_DIR ${USDR_LIB_DIR}/src/lib/lowlevel/verilator_ll)
if(NOT EXISTS ${VLL_DIR}/vpu.h)
    message(FATAL_ERROR
        "usdr-lib not found. Clone https://github.com/wavelet-lab/usdr-lib and configure with\n"
        "  -DUSDR_LIB_DIR=<path to the clone>\n"
        "(looked for ${VLL_DIR}/vpu.h)")
endif()

find_package(verilator REQUIRED HINTS $ENV{VERILATOR_ROOT} /usr/share/verilator)
find_package(Threads REQUIRED)

get_filename_component(FPGA_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../.. ABSOLUTE)
set(RTL_LIB ${FPGA_ROOT}/lib)
set(RTL_HW  ${FPGA_ROOT}/hw)
set(RTL_SIM ${CMAKE_CURRENT_SOURCE_DIR}/rtl)

# ROM images the gateware loads with $readmemh, collected in one directory
set(VSIM_DATA_DIR ${CMAKE_CURRENT_BINARY_DIR}/romdata)
file(MAKE_DIRECTORY ${VSIM_DATA_DIR})
file(GLOB_RECURSE ROM_FILES ${RTL_LIB}/*.data)
foreach(f ${ROM_FILES})
    configure_file(${f} ${VSIM_DATA_DIR} COPYONLY)
endforeach()

set(VSIM_VERILATOR_ARGS
    +1364-2005ext+v
    -O3 --x-assign fast --x-initial fast --noassert
    -Wno-fatal -Wno-lint -Wno-MULTIDRIVEN -Wno-TIMESCALEMOD -Wno-UNOPTFLAT
    -DSYM -DFE_TX_IPCORE=fe_ext_tx2
    -y ${RTL_SIM}
    -y ${FPGA_ROOT}/sym/xilinx -y ${FPGA_ROOT}/sym/lib
    -y ${RTL_HW} -y ${RTL_HW}/usdr -y ${RTL_HW}/xsdr
)
foreach(d bus cc dma dsp dsp_fft fe gpio i2c lfsr mem misc pci rffe spi uart usb xilinx)
    list(APPEND VSIM_VERILATOR_ARGS -y ${RTL_LIB}/${d})
endforeach()

set(VSIM_VERILATOR_INCLUDES ${RTL_HW} ${RTL_HW}/xsdr ${RTL_LIB}/dsp ${RTL_LIB}/usb)

# Models of the Vivado IP cores; the file names differ from the module names,
# so they are listed, not found through -y.
set(VSIM_RTL_MODELS
    ${RTL_SIM}/sim_xilinx_ip.v
    ${FPGA_ROOT}/sym/lib/cordic_1_sym.v
)

set(VSIM_COMMON_SOURCES
    core/log.cpp
    core/registry.cpp
    core/sim.cpp
    pcie/host_memory.cpp
    pcie/tlp.cpp
    pcie/tlp_log.cpp
    pcie/pcie7_bridge.cpp
    bus/i2c/i2c_bus.cpp
    bus/spi/spi_bus.cpp
    bus/uart/uart_bus.cpp
    bus/rffe/rffe_bus.cpp
    stream/sample_source.cpp
    stream/lms6_port.cpp
    stream/lms7_port.cpp
    usb/ulpi_phy.cpp
    usb/usb_host.cpp
    server/board.cpp
    server/server.cpp
    server/usbip_server.cpp
    server/main.cpp
    ${VLL_DIR}/unix_vll.c
)

# Every device model in the bus directories is built in: a new model only
# needs its source file dropped into bus/<kind>/.
file(GLOB VSIM_DEVICE_SOURCES CONFIGURE_DEPENDS
    bus/i2c/*.cpp bus/spi/*.cpp bus/uart/*.cpp bus/rffe/*.cpp)
list(REMOVE_ITEM VSIM_DEVICE_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/bus/i2c/i2c_bus.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/bus/spi/spi_bus.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/bus/uart/uart_bus.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/bus/rffe/rffe_bus.cpp)

# Everything that does not depend on the Verilated model is compiled once and
# shared by all daemons. It is an object library, not a static one: the device
# models register themselves from static constructors, and a static library
# would drop their otherwise unreferenced object files at link time.
add_library(vsim_common OBJECT ${VSIM_COMMON_SOURCES} ${VSIM_DEVICE_SOURCES})
target_include_directories(vsim_common PUBLIC ${VLL_DIR})
# main.cpp only needs verilated.h for Verilated::commandArgs()
target_include_directories(vsim_common SYSTEM PRIVATE
    ${VERILATOR_ROOT}/include ${VERILATOR_ROOT}/include/vltstd)
target_compile_definitions(vsim_common PRIVATE VSIM_DATA_DIR="${VSIM_DATA_DIR}")
target_compile_options(vsim_common PRIVATE -Wall)
target_link_libraries(vsim_common PUBLIC Threads::Threads)
if(VSIM_NATIVE)
    target_compile_options(vsim_common PRIVATE -march=native)
endif()

foreach(board ${VSIM_BOARDS})
    if(NOT EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/boards/${board}.cpp)
        message(FATAL_ERROR "Unknown board `${board}': no boards/${board}.cpp")
    endif()

    set(tgt vsim_${board})
    add_executable(${tgt} boards/${board}.cpp)
    target_link_libraries(${tgt} PRIVATE vsim_common)
    if(VSIM_TRACE)
        target_compile_definitions(${tgt} PRIVATE VSIM_TRACE)
        set(trace_arg TRACE_FST)
    else()
        set(trace_arg)
    endif()
    if(VSIM_NATIVE)
        target_compile_options(${tgt} PRIVATE -march=native)
    endif()

    verilate(${tgt}
        SOURCES ${RTL_SIM}/vsim_${board}.v ${VSIM_RTL_MODELS}
        TOP_MODULE vsim_${board}
        PREFIX Vvsim_${board}
        ${trace_arg}
        THREADS ${VSIM_THREADS}
        INCLUDE_DIRS ${VSIM_VERILATOR_INCLUDES}
        VERILATOR_ARGS ${VSIM_VERILATOR_ARGS}
    )
endforeach()

# libusb stand-in that talks USB/IP to a daemon in USB mode: runs host
# programs over the simulated USB without root (host/usbip_libusb).
find_path(VSIM_LIBUSB_INCLUDE libusb.h PATH_SUFFIXES libusb-1.0)
if(VSIM_LIBUSB_INCLUDE)
    add_library(usbip_libusb SHARED host/usbip_libusb/usbip_libusb.c)
    target_include_directories(usbip_libusb PRIVATE ${VSIM_LIBUSB_INCLUDE})
    target_compile_options(usbip_libusb PRIVATE -Wall -Wextra)
    target_link_libraries(usbip_libusb PRIVATE Threads::Threads)
else()
    message(STATUS "libusb.h not found: the usbip_libusb preload library is not built")
endif()
