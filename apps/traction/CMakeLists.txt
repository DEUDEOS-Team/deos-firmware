cmake_minimum_required(VERSION 3.20.0)

set(DTC_OVERLAY_FILE 
    "${CMAKE_CURRENT_LIST_DIR}/app.overlay"
    "${CMAKE_CURRENT_LIST_DIR}/boards/${BOARD}.overlay"
)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(deos_traction)

target_sources(app PRIVATE
    src/main.c
    ../../lib/deos_core/src/deos_core.c
    ../../lib/deos_core/src/deos_send.c
    ../../lib/deos_core/src/deos_dispatch.c
    ../../lib/deos_core/src/deos_network.c
    ../../lib/deos_core/src/deos_router.c
    ../../lib/deos_core/src/deos_fault.c
    ../../lib/deos_core/src/deos_subscription.c
    ../../lib/deos_core/src/deos_cal.c
    ../../lib/deos_core/src/deos_storage.c
    ../../lib/deos_core/src/deos_state.c
    ../../lib/deos_protocol/src/deos_codec.c
    ../../lib/deos_protocol/src/deos_frame.c
    ../../lib/deos_protocol/src/deos_registry.c
    ../../lib/deos_transport_can/src/deos_can_transport.c
    ../../lib/deos_transport_can/src/deos_can_codec.c
)

target_sources_ifdef(CONFIG_TRACTION_HALL_SPEED app PRIVATE
    src/hall_speed.c
    src/hall_sensor_zephyr.c
)

zephyr_include_directories(../common/include)
zephyr_include_directories(../../lib/deos_core/include)
zephyr_include_directories(../../lib/deos_protocol/include)
zephyr_include_directories(../../lib/deos_transport_can/include)
