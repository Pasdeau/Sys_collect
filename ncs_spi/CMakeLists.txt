# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(ads1298_acquisition)

option(STREAM_TRANSPORT_BLE "Use BLE NUS transport instead of UART" ON)

target_include_directories(app PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

if(STREAM_TRANSPORT_BLE)
  target_compile_definitions(app PRIVATE STREAM_TRANSPORT_BLE=1)
else()
  target_compile_definitions(app PRIVATE STREAM_TRANSPORT_BLE=0)
endif()

target_sources(app PRIVATE src/main.c)
