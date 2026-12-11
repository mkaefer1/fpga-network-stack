# Author:  David Sidler (david.sidler@inf.ethz.ch)

cmake_minimum_required(VERSION 3.5)
set (PROJECT_NAME rocev2)
project(${PROJECT_NAME})

# Include custom Find<Module>.cmake scripts to enable searching for Vitis HLS
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ${CMAKE_CURRENT_SOURCE_DIR}/../../cmake ${CMAKE_CURRENT_SOURCE_DIR}/../../../../../cmake)

# Project properties
set(FPGA_PART xcu55c-fsvh2892-2L-e CACHE STRING "FPGA part")
set(DATA_WIDTH 64 CACHE STRING "Width of data path in bytes")
set(CLOCK_PERIOD 4 CACHE STRING "Target clock period in nanoseconds")
set(PMTU_BYTES 4096 CACHE STRING "PMTU size.")
set(RETRANS_EN 1 CACHE STRING "Re-transmission logic enable")
set(ROCE_STACK_MAX_QPS 500 CACHE STRING "Maximum number of queue pairs the RoCE stack can support")
set(CC_MODULES "DCQCN;IDENTITY" CACHE STRING "Congestion control modules compiled into the stack (all run in parallel, one is active)")
set(CC_EXT_MODULES "" CACHE STRING "External CC modules: separate IPs behind the stack's CC ports (hls/cc_ext/<name>)")
set(CC_DEFAULT_MODULE DCQCN CACHE STRING "CC module active after reset (until software selects another one)")
set(CC_LINE_RATE_MBPS 100000 CACHE STRING "Line rate in Mb/s, used to convert CC rates to inter-packet gaps")
set(EN_ACK_ECN 1 CACHE STRING "Echo ECN CE marks in ACKs (BTH BECN bit), in addition to CNPs")

# Internal (HLS) CC modules. Their IDs are fixed in ib_transport_protocol/cc/cc_types.hpp
set(CC_MODULES_SUPPORTED DCQCN IDENTITY)
set(CC_MODULE_DEFINES "")
foreach(CC_MOD IN LISTS CC_MODULES)
   if(NOT CC_MOD IN_LIST CC_MODULES_SUPPORTED)
      message(FATAL_ERROR "CC_MODULES: unknown module '${CC_MOD}' (supported: ${CC_MODULES_SUPPORTED})")
   endif()
   string(APPEND CC_MODULE_DEFINES "#define CC_MOD_${CC_MOD}\n")
endforeach()
# External CC modules (separate IPs). Their IDs are fixed in cc_types.hpp as well (16+)
set(CC_EXT_MODULES_SUPPORTED EXT_IDENTITY EXT_ML_GENERAL)
foreach(CC_MOD IN LISTS CC_EXT_MODULES)
   if(NOT CC_MOD IN_LIST CC_EXT_MODULES_SUPPORTED)
      message(FATAL_ERROR "CC_EXT_MODULES: unknown module '${CC_MOD}' (supported: ${CC_EXT_MODULES_SUPPORTED})")
   endif()
endforeach()
if(NOT CC_DEFAULT_MODULE IN_LIST CC_MODULES AND NOT CC_DEFAULT_MODULE IN_LIST CC_EXT_MODULES)
   message(FATAL_ERROR "CC_DEFAULT_MODULE '${CC_DEFAULT_MODULE}' must be one of CC_MODULES (${CC_MODULES}) or CC_EXT_MODULES (${CC_EXT_MODULES})")
endif()

# Make sure Vitis HLS is installed
find_package(VitisHLS REQUIRED)
if (NOT VITIS_HLS_FOUND)
   message(FATAL_ERROR "Vitis HLS not found.")
endif()

# IP path
if(DEFINED ENV{IPREPO_DIR})
   set(IPREPO_DIR $ENV{IPREPO_DIR})
elseif(NOT IPREPO_DIR)
   set(IPREPO_DIR ${CMAKE_CURRENT_SOURCE_DIR}/iprepo/)
endif()

# Source files, dependencies
include_directories(${CMAKE_CURRENT_BINARY_DIR})

configure_file(${CMAKE_CURRENT_SOURCE_DIR}/../ipv4/ipv4_config.hpp.in ipv4_config.hpp)
configure_file(${CMAKE_CURRENT_SOURCE_DIR}/../ipv6/ipv6_config.hpp.in ipv6_config.hpp)
configure_file(${CMAKE_CURRENT_SOURCE_DIR}/../udp/udp_config.hpp.in udp_config.hpp)
configure_file(${CMAKE_CURRENT_SOURCE_DIR}/rocev2_config.hpp.in rocev2_config.hpp)
configure_file(${CMAKE_CURRENT_SOURCE_DIR}/make.tcl.in make.tcl)

# C simulation of test_ib_transport.cpp (not part of the regular build)
set(CSIM_MARK_CE_EVERY 0 CACHE STRING "csim: mark every Nth packet ECN CE in the simulated switch (0 = off)")
configure_file(${CMAKE_CURRENT_SOURCE_DIR}/csim.tcl.in csim.tcl)

set(HLS_DEPENDS
   ${CMAKE_CURRENT_SOURCE_DIR}/rocev2.cpp 
   ${CMAKE_CURRENT_SOURCE_DIR}/rocev2.hpp
   ${CMAKE_CURRENT_SOURCE_DIR}/rocev2_config.hpp.in
   ${CMAKE_CURRENT_SOURCE_DIR}/test_ib_transport.cpp
)

# 'services' target for Coyote, which runs HLS synthesis and IP export
if (NOT TARGET services)
   add_custom_target(services)
endif()

if(VITIS_HLS_MODE STREQUAL "vitis_hls")
   add_custom_target(
      services.${PROJECT_NAME}
      COMMAND ${VITIS_HLS_BINARY} -f make.tcl
      DEPENDS ${HLS_DEPENDS}
   )
else()
   add_custom_target(
      services.${PROJECT_NAME}
      COMMAND ${VITIS_HLS_BINARY} --tcl make.tcl --mode hls
      DEPENDS ${HLS_DEPENDS}
   )
endif()

add_dependencies(services services.${PROJECT_NAME})

if(VITIS_HLS_MODE STREQUAL "vitis_hls")
   add_custom_target(csim.${PROJECT_NAME} COMMAND ${VITIS_HLS_BINARY} -f csim.tcl)
else()
   add_custom_target(csim.${PROJECT_NAME} COMMAND ${VITIS_HLS_BINARY} --tcl csim.tcl --mode hls)
endif()
