cmake_minimum_required(VERSION 3.20.0)

# Hem ortak app.overlay hem de karta ozel overlay birlikte okunsun
set(DTC_OVERLAY_FILE
    "${CMAKE_CURRENT_LIST_DIR}/app.overlay"
    "${CMAKE_CURRENT_LIST_DIR}/boards/${BOARD}.overlay"
)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(deos_bms_gateway)

target_sources(app PRIVATE
    src/main.cpp
    src/bms_gateway.cpp
    src/daly_parser.cpp

    ../../lib/deos_core/src/deos_core.c
    ../../lib/deos_core/src/deos_send.c
    ../../lib/deos_core/src/deos_dispatch.c
    ../../lib/deos_core/src/deos_network.c
    ../../lib/deos_core/src/deos_router.c
    ../../lib/deos_core/src/deos_fault.c
    ../../lib/deos_core/src/deos_subscription.c
    ../../lib/deos_core/src/deos_cal.c
    ../../lib/deos_core/src/deos_state.c
    ../../lib/deos_protocol/src/deos_codec.c
    ../../lib/deos_protocol/src/deos_frame.c
    ../../lib/deos_protocol/src/deos_registry.c
    ../../lib/deos_transport_can/src/deos_can_transport.c
    ../../lib/deos_transport_can/src/deos_can_codec.c
)

# <vehicle/safety_config.h> buradan geliyor
zephyr_include_directories(../common/include)
zephyr_include_directories(../../lib/deos_core/include)
zephyr_include_directories(../../lib/deos_protocol/include)
zephyr_include_directories(../../lib/deos_transport_can/include)

# C++ icin proje kurali (NEW_NODE_GUIDE)
target_compile_options(app PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-fno-threadsafe-statics>)
